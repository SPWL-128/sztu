#include "exp6_mission/skill_action_node.hpp"

#include <chrono>
#include <memory>
#include <utility>

#include "exp6_mission/error_codes.hpp"

namespace exp6
{
SkillActionNode::SkillActionNode(const std::string& name,
                                 const BT::NodeConfiguration& config)
  : BT::StatefulActionNode(name, config)
{
}

BT::PortsList SkillActionNode::providedPorts()
{
  return { BT::InputPort<std::string>("skill"),
           BT::InputPort<std::string>("params", "{}", ""),
           BT::InputPort<double>("timeout_s", 0.0, ""),
           BT::InputPort<std::string>("output_key", "skill_result", "") };
}

std::shared_ptr<MissionContext> SkillActionNode::context() const
{
  std::shared_ptr<MissionContext> context;
  if (!config().blackboard->get("mission_context", context))
  {
    return nullptr;
  }
  return context;
}

BT::NodeStatus SkillActionNode::onStart()
{
  call_ = std::make_shared<CallState>();
  has_timeout_ = false;
  entered_ = false;
  context_ = context();
  if (!context_)
  {
    return BT::NodeStatus::FAILURE;
  }
  if (!getInput("skill", skill_) || skill_.empty())
  {
    finish_failure(error_codes::kSkillBadRequest, "missing skill", false);
    return BT::NodeStatus::FAILURE;
  }
  if (!getInput("params", params_))
  {
    params_ = "{}";
  }
  if (!getInput("timeout_s", timeout_s_))
  {
    timeout_s_ = 0.0;
  }
  if (!getInput("output_key", output_key_))
  {
    output_key_ = "skill_result";
  }
  if (context_->canceled())
  {
    finish_failure(error_codes::kTaskCanceled, "mission cancel requested",
                   false);
    return BT::NodeStatus::FAILURE;
  }
  if (context_->timed_out())
  {
    finish_failure(error_codes::kMissionTimeout, "mission deadline exceeded",
                   false);
    return BT::NodeStatus::FAILURE;
  }
  if (!context_->skill_client || !context_->skill_client->action_server_is_ready())
  {
    finish_failure(error_codes::kSkillUnavailable,
                   "skill action server unavailable", false);
    return BT::NodeStatus::FAILURE;
  }

  context_->node_enter(name(), skill_);
  entered_ = true;

  auto goal = std::make_shared<SkillCommand::Goal>();
  goal->task_id = context_->task_id;
  goal->skill = skill_;
  goal->params_json = params_;
  goal->timeout_s = static_cast<float>(timeout_s_);
  has_timeout_ = timeout_s_ > 0.0;
  if (has_timeout_)
  {
    deadline_ = std::chrono::steady_clock::now() +
                std::chrono::milliseconds(
                    static_cast<int64_t>(timeout_s_ * 1000.0));
  }

  const auto state = call_;
  const std::weak_ptr<MissionContext> weak_context = context_;
  rclcpp_action::Client<SkillCommand>::SendGoalOptions options;
  options.goal_response_callback =
      [state](GoalHandle::SharedPtr handle)
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->goal_handle = handle;
    state->rejected = (handle == nullptr);
  };
  options.feedback_callback =
      [weak_context](GoalHandle::SharedPtr,
                     const std::shared_ptr<const SkillCommand::Feedback>
                         feedback)
  {
    if (auto context = weak_context.lock())
    {
      context->skill_feedback(feedback->state, feedback->detail);
    }
  };
  options.result_callback =
      [state](const GoalHandle::WrappedResult& result)
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->result = result;
    state->result_ready = true;
  };

  try
  {
    context_->skill_client->async_send_goal(*goal, options);
  }
  catch (const std::exception& exc)
  {
    finish_failure(error_codes::kSkillUnavailable, exc.what(), false);
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SkillActionNode::onRunning()
{
  if (!context_ || !call_)
  {
    return BT::NodeStatus::FAILURE;
  }
  if (context_->canceled())
  {
    cancel_goal();
    finish_failure(error_codes::kTaskCanceled, "mission cancel requested",
                   false);
    return BT::NodeStatus::FAILURE;
  }
  if (context_->timed_out())
  {
    cancel_goal();
    finish_failure(error_codes::kMissionTimeout, "mission deadline exceeded",
                   false);
    return BT::NodeStatus::FAILURE;
  }
  if (has_timeout_ &&
      std::chrono::steady_clock::now() >= deadline_)
  {
    cancel_goal();
    finish_failure(error_codes::kSkillTimeout,
                   "skill timeout: " + skill_, true);
    return BT::NodeStatus::FAILURE;
  }

  bool rejected = false;
  bool result_ready = false;
  GoalHandle::WrappedResult result;
  {
    std::lock_guard<std::mutex> lock(call_->mutex);
    rejected = call_->rejected;
    result_ready = call_->result_ready;
    if (result_ready)
    {
      result = call_->result;
    }
  }
  if (rejected)
  {
    finish_failure(error_codes::kSkillRejected, "skill goal rejected", false);
    return BT::NodeStatus::FAILURE;
  }
  if (!result_ready)
  {
    return BT::NodeStatus::RUNNING;
  }

  if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
      result.result->success)
  {
    config().blackboard->set(output_key_, result.result->result_json);
    context_->clear_last_error();
    if (entered_)
    {
      context_->node_exit(name(), "SUCCESS", "");
      entered_ = false;
    }
    return BT::NodeStatus::SUCCESS;
  }

  std::string code = error_codes::kSkillInternalError;
  std::string detail = "skill failed without result";
  bool retryable = false;
  if (result.code == rclcpp_action::ResultCode::CANCELED)
  {
    code = error_codes::kTaskCanceled;
    detail = "skill goal canceled";
  }
  else if (result.result)
  {
    code = result.result->error_code.empty() ? code
                                             : result.result->error_code;
    detail = result.result->detail;
    retryable = result.result->retryable;
  }
  finish_failure(code, detail, retryable);
  return BT::NodeStatus::FAILURE;
}

void SkillActionNode::onHalted()
{
  cancel_goal();
  if (context_ && entered_)
  {
    context_->node_exit(name(), "HALTED", "");
  }
  entered_ = false;
  call_.reset();
  context_.reset();
}

void SkillActionNode::cancel_goal()
{
  if (!context_ || !context_->skill_client || !call_)
  {
    return;
  }
  GoalHandle::SharedPtr handle;
  {
    std::lock_guard<std::mutex> lock(call_->mutex);
    handle = call_->goal_handle;
  }
  if (handle)
  {
    context_->skill_client->async_cancel_goal(handle);
  }
}

void SkillActionNode::finish_failure(const std::string& code,
                                     const std::string& detail,
                                     bool retryable)
{
  if (context_)
  {
    context_->set_last_error(
        SkillFailure{ code, detail, skill_, retryable });
    if (entered_)
    {
      context_->node_exit(name(), "FAILURE", code);
      entered_ = false;
    }
  }
}
}  // namespace exp6
