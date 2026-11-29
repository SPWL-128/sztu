#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <rcl_action/action_server.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "exp6_interfaces/action/execute_task.hpp"
#include "exp6_interfaces/action/skill_command.hpp"
#include "exp6_mission/check_flag.hpp"
#include "exp6_mission/error_codes.hpp"
#include "exp6_mission/event_logger.hpp"
#include "exp6_mission/mission_context.hpp"
#include "exp6_mission/recovery_fallback.hpp"
#include "exp6_mission/retry_if_retryable.hpp"
#include "exp6_mission/skill_action_node.hpp"

namespace exp6
{
namespace
{
using ExecuteTask = exp6_interfaces::action::ExecuteTask;
using SkillCommand = exp6_interfaces::action::SkillCommand;
using ExecuteGoalHandle = rclcpp_action::ServerGoalHandle<ExecuteTask>;
using SkillGoalHandle = rclcpp_action::ClientGoalHandle<SkillCommand>;

struct LegSpec
{
  std::string floor{ "F1" };
  std::string color{ "red" };
  std::string cube_model{ "cube_red_f1_a1" };
  std::string observe_target{ "f1_observe_table_a" };
  std::string bin_target{ "f1_bin_red" };
  std::string bin_model{ "bin_red_f1" };
  bool place{ true };
};

const std::map<std::string, double> kDefaultTimeouts = {
  { "navigate_observe", 1200.0 }, { "observe", 120.0 },
  { "plan_stance", 15.0 },        { "navigate_stance", 1200.0 },
  { "revalidate", 120.0 },        { "grasp", 90.0 },
  { "retreat", 30.0 },            { "navigate_bin", 1200.0 },
  { "place", 60.0 },              { "verify", 15.0 },
  { "navigate_stairs", 600.0 },   { "set_floor", 120.0 },
  { "stow_arm", 60.0 },           { "stop", 5.0 },
};

const std::map<std::string, int> kDefaultRetries = {
  { "navigate_observe", 1 }, { "observe", 1 },
  { "navigate_stance", 1 },  { "revalidate", 1 },
  { "grasp", 1 },            { "retreat", 1 },
  { "navigate_bin", 1 },     { "place", 1 },
  { "verify", 2 },           { "navigate_stairs", 1 },
  { "set_floor", 1 },        { "stow_arm", 1 },
};

std::string make_run_id()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t seconds = std::chrono::system_clock::to_time_t(now);
  std::tm local_tm{};
  localtime_r(&seconds, &local_tm);
  char buffer[32]{};
  std::strftime(buffer, sizeof(buffer), "%Y%m%d-%H%M%S", &local_tm);
  return buffer;
}

std::string env_or(const char* name, const std::string& fallback)
{
  const char* value = std::getenv(name);
  return value == nullptr ? fallback : std::string(value);
}

template <typename T>
T yaml_value(const YAML::Node& node, const std::string& key,
             const T& fallback)
{
  if (!node || !node.IsMap() || !node[key])
  {
    return fallback;
  }
  try
  {
    return node[key].as<T>();
  }
  catch (const YAML::Exception&)
  {
    return fallback;
  }
}

std::string cube_id_from(const BT::Blackboard::Ptr& blackboard,
                         const std::string& color)
{
  std::string raw;
  try
  {
    if (blackboard->get("detection", raw) && !raw.empty())
    {
      const auto payload = nlohmann::json::parse(raw);
      if (payload.contains("block_id") && payload["block_id"].is_string())
      {
        const auto block_id = payload["block_id"].get<std::string>();
        if (!block_id.empty())
        {
          return block_id;
        }
      }
    }
  }
  catch (const std::exception&)
  {
    // BehaviorTree.CPP creates empty blackboard entries for unresolved
    // {port} references; an early failure can reach this before detection.
  }
  return color;
}

std::string cube_ids_json_from(const BT::Blackboard::Ptr& blackboard)
{
  nlohmann::json ids = nlohmann::json::array();
  for (const char* key : { "detection_leg1", "detection_leg2" })
  {
    std::string raw;
    try
    {
      if (!blackboard->get(key, raw) || raw.empty())
      {
        continue;
      }
      const auto payload = nlohmann::json::parse(raw);
      if (payload.contains("block_id") && payload["block_id"].is_string())
      {
        ids.push_back(payload["block_id"].get<std::string>());
      }
    }
    catch (const std::exception&)
    {
      // Empty/unset detection key on an early stair failure: no cube ID.
    }
  }
  return ids.dump();
}
}  // namespace

class MissionServer : public rclcpp::Node
{
public:
  MissionServer()
    : rclcpp::Node("mission_server")
  {
    declare_parameter("config_file", "");
    declare_parameter("nav_targets", "");
    declare_parameter("world_layout", "");
    declare_parameter("robot_id", "robot1");
    declare_parameter("logs_dir", env_or("EXP6_LOGS", "logs"));
    declare_parameter("run_id", env_or("EXP6_RUN_ID", ""));
    declare_parameter("case", env_or("EXP6_CASE", "demo"));
    declare_parameter("test_id", env_or("EXP6_TEST_ID", ""));
    declare_parameter("seed", 7);
    declare_parameter("bt_tree", "");
    declare_parameter("git_commit", env_or("EXP6_GIT_COMMIT", ""));

    config_file_ = get_parameter("config_file").as_string();
    robot_id_ = get_parameter("robot_id").as_string();
    logs_dir_ = get_parameter("logs_dir").as_string();
    run_id_ = get_parameter("run_id").as_string();
    if (run_id_.empty())
    {
      run_id_ = make_run_id();
    }
    case_name_ = get_parameter("case").as_string();
    test_id_ = get_parameter("test_id").as_string();
    seed_ = get_parameter("seed").as_int();
    git_commit_ = get_parameter("git_commit").as_string();

    load_config();
    logger_ = std::make_unique<EventLogger>(
        run_id_, robot_id_, "exp6_mission", logs_dir_,
        [this]() { return this->now().seconds(); }, test_id_, case_name_,
        seed_, git_commit_);

    callback_group_ = create_callback_group(
        rclcpp::CallbackGroupType::Reentrant);
    skill_client_ = rclcpp_action::create_client<SkillCommand>(
        this, "skill/execute", callback_group_);
    if (!skill_client_->wait_for_action_server(std::chrono::seconds(10)))
    {
      RCLCPP_WARN(get_logger(),
                  "skill action server not ready within 10s; goals will "
                  "fail with SKILL_UNAVAILABLE");
    }
    state_pub_ = create_publisher<std_msgs::msg::String>("mission/state", 10);
    cancel_service_ = create_service<std_srvs::srv::Trigger>(
        "mission/cancel",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
          cancel_requested_.store(true);
          response->success = true;
          response->message = "cancel requested";
        },
        rmw_qos_profile_services_default, callback_group_);

    factory_.registerNodeType<SkillActionNode>("Skill");
    factory_.registerNodeType<RetryIfRetryable>("RetryIfRetryable");
    factory_.registerNodeType<RecoveryFallback>("RecoveryFallback");
    factory_.registerNodeType<CheckFlag>("CheckFlag");
    factory_.registerNodeType<CheckErrorCode>("CheckErrorCode");
    factory_.registerBehaviorTreeFromFile(tree_file_);
    if (cross_floor_tree_file_ != tree_file_)
    {
      factory_.registerBehaviorTreeFromFile(cross_floor_tree_file_);
    }

    action_server_ = rclcpp_action::create_server<ExecuteTask>(
        this, "mission/execute_task",
        std::bind(&MissionServer::handle_goal, this, std::placeholders::_1,
                  std::placeholders::_2),
        std::bind(&MissionServer::handle_cancel, this, std::placeholders::_1),
        std::bind(&MissionServer::handle_accepted, this,
                  std::placeholders::_1),
        rcl_action_server_get_default_options(), callback_group_);

    RCLCPP_INFO(get_logger(), 
        "mission_server ready robot=%s tree=%s cross_tree=%s timeout=%.1fs "
        "cross_timeout=%.1fs legs=%zu retries=%zu",
        robot_id_.c_str(), tree_file_.c_str(),
        cross_floor_tree_file_.c_str(), mission_timeout_s_,
        cross_floor_timeout_s_, cross_floor_legs_.size(), retry_.size());
  }

  ~MissionServer() override
  {
    shutdown();
    if (logger_)
    {
      logger_->close();
    }
  }

  void shutdown()
  {
    cancel_requested_.store(true);
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_.joinable())
    {
      worker_.join();
    }
  }

private:
  void load_config()
  {
    if (!config_file_.empty() &&
        std::filesystem::exists(config_file_))
    {
      config_ = YAML::LoadFile(config_file_);
    }
    YAML::Node bt;
    if (config_.IsMap())
    {
      bt = config_["bt"];
    }
    tick_period_ms_ = yaml_value<int>(bt, "tick_period_ms", 100);
    mission_timeout_s_ = yaml_value<double>(bt, "mission_timeout_s", 300.0);
    const std::string tree_name =
        yaml_value<std::string>(bt, "tree_file", "pick_place.xml");
    const std::string cross_tree_name =
        yaml_value<std::string>(bt, "cross_floor_tree_file",
                                "cross_floor.xml");

    YAML::Node skills;
    if (config_.IsMap())
    {
      skills = config_["skills"];
    }
    for (const auto& [skill, default_timeout] : kDefaultTimeouts)
    {
      YAML::Node skill_cfg;
      if (skills.IsMap())
      {
        skill_cfg = skills[skill];
      }
      skill_timeouts_[skill] =
          yaml_value<double>(skill_cfg, "timeout_s", default_timeout);
    }

    YAML::Node retry;
    if (bt.IsMap())
    {
      retry = bt["retry"];
    }
    for (const auto& [skill, default_retries] : kDefaultRetries)
    {
      retry_[skill] = yaml_value<int>(retry, skill, default_retries);
    }

    tree_file_ = get_parameter("bt_tree").as_string();
    if (tree_file_.empty())
    {
      const std::string share =
          ament_index_cpp::get_package_share_directory("exp6_mission");
      tree_file_ = (std::filesystem::path(share) / "bt" / tree_name).string();
      if (!std::filesystem::exists(tree_file_))
      {
        const auto source = std::filesystem::path(config_file_)
                                .parent_path()
                                .parent_path() /
                            "ros2_ws" / "src" / "exp6_mission" / "bt" /
                            tree_name;
        if (std::filesystem::exists(source))
        {
          tree_file_ = source.string();
        }
      }
    }
    if (!std::filesystem::exists(tree_file_))
    {
      throw std::runtime_error("behavior tree not found: " + tree_file_);
    }

    const std::string share =
        ament_index_cpp::get_package_share_directory("exp6_mission");
    cross_floor_tree_file_ =
        (std::filesystem::path(share) / "bt" / cross_tree_name).string();
    if (!std::filesystem::exists(cross_floor_tree_file_))
    {
      const auto source = std::filesystem::path(config_file_)
                              .parent_path()
                              .parent_path() /
                          "ros2_ws" / "src" / "exp6_mission" / "bt" /
                          cross_tree_name;
      if (std::filesystem::exists(source))
      {
        cross_floor_tree_file_ = source.string();
      }
    }
    if (!std::filesystem::exists(cross_floor_tree_file_))
    {
      throw std::runtime_error(
          "cross-floor behavior tree not found: " +
          cross_floor_tree_file_);
    }

    cross_floor_legs_.clear();
    cross_floor_timeout_s_ = 1800.0;
    if (config_.IsMap() && config_["cross_floor"])
    {
      const auto cross = config_["cross_floor"];
      cross_floor_timeout_s_ =
          yaml_value<double>(cross, "mission_timeout_s", 1800.0);
      const auto legs = cross["legs"];
      if (legs && legs.IsSequence())
      {
        for (const auto& item : legs)
        {
          LegSpec leg;
          leg.floor = yaml_value<std::string>(item, "floor", "F1");
          leg.color = yaml_value<std::string>(item, "color", "red");
          leg.cube_model =
              yaml_value<std::string>(item, "cube_model", "");
          leg.observe_target =
              yaml_value<std::string>(item, "observe_target", "");
          leg.bin_target =
              yaml_value<std::string>(item, "bin_target", "");
          leg.bin_model =
              yaml_value<std::string>(item, "bin_model", "");
          leg.place = yaml_value<bool>(item, "place", true);
          cross_floor_legs_.push_back(leg);
        }
      }
    }
  }

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID&,
      std::shared_ptr<const ExecuteTask::Goal>)
  {
    if (busy_.exchange(true))
    {
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<ExecuteGoalHandle>)
  {
    cancel_requested_.store(true);
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<ExecuteGoalHandle> goal_handle)
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_.joinable())
    {
      worker_.join();
    }
    worker_ = std::thread(
        [this, goal_handle]() { execute_goal(goal_handle); });
  }

  void publish_state(const std::string& state, const std::string& detail,
                     const std::shared_ptr<ExecuteGoalHandle>& goal_handle)
  {
    std_msgs::msg::String message;
    message.data = state;
    state_pub_->publish(message);
    if (goal_handle)
    {
      auto feedback = std::make_shared<ExecuteTask::Feedback>();
      feedback->state = state;
      feedback->detail = detail;
      try
      {
        goal_handle->publish_feedback(feedback);
      }
      catch (const std::exception&)
      {
      }
    }
    RCLCPP_INFO(get_logger(), "mission.state %s %s", state.c_str(),
                detail.c_str());
  }

  std::string observe_params(const LegSpec& leg) const
  {
    const nlohmann::json payload = {
      { "target_id", leg.observe_target },
      { "color", leg.color },
      { "floor", leg.floor },
      { "position_tolerance", 0.40 },
      { "yaw_tolerance", 3.15 },
    };
    return payload.dump();
  }

  std::string bin_params(const LegSpec& leg) const
  {
    const nlohmann::json payload = {
      { "target_id", leg.bin_target },
      { "floor", leg.floor },
      { "position_tolerance", 0.40 },
      { "yaw_tolerance", 3.15 },
    };
    return payload.dump();
  }

  void send_stop_skill(const std::string& task_id)
  {
    if (!skill_client_ || !skill_client_->action_server_is_ready())
    {
      return;
    }
    struct StopState
    {
      std::mutex mutex;
      std::condition_variable cv;
      bool done{ false };
    };
    auto state = std::make_shared<StopState>();
    auto goal = std::make_shared<SkillCommand::Goal>();
    goal->task_id = task_id;
    goal->skill = "stop";
    goal->params_json = "{}";
    goal->timeout_s = 2.0F;

    rclcpp_action::Client<SkillCommand>::SendGoalOptions options;
    options.goal_response_callback =
        [state](SkillGoalHandle::SharedPtr handle)
    {
      if (!handle)
      {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->done = true;
        state->cv.notify_all();
      }
    };
    options.result_callback = [state](const SkillGoalHandle::WrappedResult&)
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      state->done = true;
      state->cv.notify_all();
    };
    try
    {
      skill_client_->async_send_goal(*goal, options);
    }
    catch (const std::exception&)
    {
      return;
    }
    std::unique_lock<std::mutex> lock(state->mutex);
    state->cv.wait_for(lock, std::chrono::seconds(2),
                       [&state]() { return state->done; });
  }

  void record_result(const std::shared_ptr<MissionContext>& context,
                     const ExecuteTask::Result& result,
                     const std::string& final_state)
  {
    logger_->event(
        "task.result", result.success ? "INFO" : "ERROR", true,
        context->task_id, result.cube_id, result.error_code, "",
        final_state,
        nlohmann::json{ { "success", result.success },
                        { "detail", result.detail },
                        { "cube_ids_json", result.cube_ids_json } });
  }

  void execute_goal(const std::shared_ptr<ExecuteGoalHandle>& goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    const std::string task_type =
        goal->task_type.empty() ? "pick_place" : goal->task_type;
    const bool cross = task_type == "cross_floor";
    std::string color =
        goal->target_color.empty() ? "red" : goal->target_color;
    if (cross && !cross_floor_legs_.empty())
    {
      color = cross_floor_legs_.front().color;
    }
    const double timeout_s = goal->timeout_s > 0.0F
                                 ? static_cast<double>(goal->timeout_s)
                                 : (cross ? cross_floor_timeout_s_
                                          : mission_timeout_s_);
    auto context = std::make_shared<MissionContext>();
    context->logger = logger_.get();
    context->skill_client = skill_client_;
    context->task_id = goal->task_id.empty() ? "pick_" + run_id_
                                              : goal->task_id;
    context->robot_id = robot_id_;
    context->cancel_flag = &cancel_requested_;
    context->deadline =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<int64_t>(timeout_s * 1000.0));
    context->publish_state =
        [this, goal_handle](const std::string& state,
                            const std::string& detail)
    {
      publish_state(state, detail, goal_handle);
    };

    auto blackboard = BT::Blackboard::create();
    blackboard->set("mission_context", context);
    blackboard->set("task_id", context->task_id);
    blackboard->set("task_type", task_type);
    blackboard->set("target_color", color);
    blackboard->set("place", static_cast<bool>(goal->place));
    blackboard->set(
        "stairs_up_params",
        nlohmann::json{ { "from", "F1" }, { "to", "F2" },
                        { "direction", "up" } }.dump());
    blackboard->set(
        "stairs_down_params",
        nlohmann::json{ { "from", "F2" }, { "to", "F1" },
                        { "direction", "down" } }.dump());
    blackboard->set(
        "floor_f2_params",
        nlohmann::json{ { "floor", "F2" },
                        { "direction", "up" } }.dump());
    blackboard->set(
        "floor_f1_params",
        nlohmann::json{ { "floor", "F1" },
                        { "direction", "down" } }.dump());
    blackboard->set("stow_params", "{}");
    if (cross)
    {
      if (cross_floor_legs_.size() < 2)
      {
        auto result = std::make_shared<ExecuteTask::Result>();
        result->success = false;
        result->error_code = error_codes::kConfigError;
        result->detail = "cross_floor.legs needs at least two entries";
        record_result(context, *result, "FAILED");
        publish_state("FAILED", result->detail, goal_handle);
        goal_handle->abort(result);
        busy_.store(false);
        cancel_requested_.store(false);
        return;
      }
      for (size_t index = 0; index < 2; ++index)
      {
        const std::string prefix = "leg" + std::to_string(index + 1) + "_";
        const auto& leg = cross_floor_legs_[index];
        blackboard->set(prefix + "observe_params", observe_params(leg));
        blackboard->set(prefix + "bin_params", bin_params(leg));
        blackboard->set(prefix + "place", leg.place);
        blackboard->set(prefix + "color", leg.color);
        blackboard->set(prefix + "floor", leg.floor);
      }
      blackboard->set("observe_params",
                      observe_params(cross_floor_legs_.front()));
      blackboard->set("bin_params",
                      bin_params(cross_floor_legs_.front()));
    }
    else
    {
      LegSpec leg;
      leg.color = color;
      blackboard->set("observe_params", observe_params(leg));
      blackboard->set("bin_params", bin_params(leg));
    }
    for (const auto& [skill, timeout] : skill_timeouts_)
    {
      blackboard->set("timeout_" + skill, timeout);
    }
    for (const auto& [skill, retries] : retry_)
    {
      blackboard->set("retry_" + skill, retries);
    }

    nlohmann::json legs_json = nlohmann::json::array();
    for (const auto& leg : cross_floor_legs_)
    {
      legs_json.push_back(nlohmann::json{
        { "floor", leg.floor },
        { "color", leg.color },
        { "cube_model", leg.cube_model },
        { "observe_target", leg.observe_target },
        { "bin_target", leg.bin_target },
        { "bin_model", leg.bin_model },
        { "place", leg.place },
      });
    }
    logger_->event(
        "task.assigned", "INFO", true, context->task_id, "", "", "", "",
        nlohmann::json{ { "color", color },
                        { "place", static_cast<bool>(goal->place) },
                        { "task_type", task_type },
                        { "timeout_s", timeout_s },
                        { "legs", cross ? legs_json
                                        : nlohmann::json::array() } });

    BT::Tree tree;
    try
    {
      tree = factory_.createTree(
          cross ? "CrossFloor" : "PickPlace", blackboard);
    }
    catch (const std::exception& exc)
    {
      auto result = std::make_shared<ExecuteTask::Result>();
      result->success = false;
      result->error_code = error_codes::kBtInternalError;
      result->detail = exc.what();
      record_result(context, *result, "FAILED");
      publish_state("FAILED", result->detail, goal_handle);
      goal_handle->abort(result);
      busy_.store(false);
      cancel_requested_.store(false);
      return;
    }

    ExecuteTask::Result result;
    result.success = false;
    result.error_code = "";
    result.detail = "";
    result.cube_id = "";
    result.cube_ids_json = "";
    const auto set_cube_ids = [&](ExecuteTask::Result& value)
    {
      if (cross)
      {
        value.cube_ids_json = cube_ids_json_from(blackboard);
        try
        {
          const auto ids = nlohmann::json::parse(value.cube_ids_json);
          value.cube_id = ids.empty()
                              ? color
                              : ids.front().get<std::string>();
        }
        catch (const std::exception&)
        {
          value.cube_id = color;
        }
      }
      else
      {
        value.cube_id = cube_id_from(blackboard, color);
        value.cube_ids_json =
            nlohmann::json::array({ value.cube_id }).dump();
      }
    };
    bool finished = false;
    bool need_stop = false;

    while (rclcpp::ok() && !finished)
    {
      if (cancel_requested_.load() || goal_handle->is_canceling())
      {
        tree.haltTree();
        need_stop = true;
        result.success = false;
        result.error_code = error_codes::kTaskCanceled;
        result.detail = "mission cancel requested";
        set_cube_ids(result);
        logger_->event("mission.canceled", "WARN", true, context->task_id,
                       result.cube_id, result.error_code, "", "CANCELED",
                       nlohmann::json{ { "detail", result.detail } });
        publish_state("CANCELED", result.detail, goal_handle);
        record_result(context, result, "CANCELED");
        {
          const auto cancel_result =
              std::make_shared<ExecuteTask::Result>(result);
          if (goal_handle->is_canceling())
          {
            goal_handle->canceled(cancel_result);
          }
          else
          {
            goal_handle->abort(cancel_result);
          }
        }
        finished = true;
        break;
      }
      if (context->timed_out())
      {
        tree.haltTree();
        need_stop = true;
        result.success = false;
        result.error_code = error_codes::kMissionTimeout;
        result.detail = "mission deadline exceeded";
        set_cube_ids(result);
        logger_->event("mission.timeout", "ERROR", true, context->task_id,
                       result.cube_id, result.error_code, "", "TIMEOUT",
                       nlohmann::json{ { "detail", result.detail } });
        publish_state("TIMEOUT", result.detail, goal_handle);
        record_result(context, result, "TIMEOUT");
        goal_handle->abort(
            std::make_shared<ExecuteTask::Result>(result));
        finished = true;
        break;
      }

      BT::NodeStatus status = BT::NodeStatus::IDLE;
      try
      {
        status = tree.tickRoot();
      }
      catch (const std::exception& exc)
      {
        tree.haltTree();
        need_stop = true;
        result.success = false;
        result.error_code = error_codes::kBtInternalError;
        result.detail = exc.what();
        set_cube_ids(result);
        publish_state("FAILED", result.detail, goal_handle);
        record_result(context, result, "FAILED");
        goal_handle->abort(
            std::make_shared<ExecuteTask::Result>(result));
        finished = true;
        break;
      }

      if (status == BT::NodeStatus::SUCCESS)
      {
        result.success = true;
        result.error_code = "";
        result.detail = "ok";
        set_cube_ids(result);
        publish_state("SUCCEEDED", result.detail, goal_handle);
        record_result(context, result, "SUCCEEDED");
        goal_handle->succeed(
            std::make_shared<ExecuteTask::Result>(result));
        finished = true;
        break;
      }
      if (status == BT::NodeStatus::FAILURE)
      {
        const SkillFailure failure = context->last_error();
        result.success = false;
        result.error_code = failure.code.empty()
                                ? error_codes::kBtInternalError
                                : failure.code;
        result.detail = failure.detail.empty() ? "behavior tree failed"
                                               : failure.detail;
        set_cube_ids(result);
        need_stop = true;
        publish_state("FAILED", result.detail, goal_handle);
        record_result(context, result, "FAILED");
        goal_handle->abort(
            std::make_shared<ExecuteTask::Result>(result));
        finished = true;
        break;
      }

      std::this_thread::sleep_for(
          std::chrono::milliseconds(tick_period_ms_));
    }

    if (!finished)
    {
      tree.haltTree();
      need_stop = true;
      result.success = false;
      result.error_code = error_codes::kTaskCanceled;
      result.detail = "mission stopped";
      set_cube_ids(result);
      record_result(context, result, "CANCELED");
      try
      {
        goal_handle->abort(
            std::make_shared<ExecuteTask::Result>(result));
      }
      catch (const std::exception&)
      {
      }
    }
    if (need_stop)
    {
      send_stop_skill(context->task_id);
    }
    busy_.store(false);
    cancel_requested_.store(false);
  }

  std::string config_file_;
  std::string robot_id_;
  std::string logs_dir_;
  std::string run_id_;
  std::string case_name_;
  std::string test_id_;
  std::string git_commit_;
  int seed_{ 7 };
  YAML::Node config_;
  std::string tree_file_;
  std::string cross_floor_tree_file_;
  std::vector<LegSpec> cross_floor_legs_;
  int tick_period_ms_{ 100 };
  double mission_timeout_s_{ 300.0 };
  double cross_floor_timeout_s_{ 1800.0 };
  std::map<std::string, double> skill_timeouts_;
  std::map<std::string, int> retry_;

  std::unique_ptr<EventLogger> logger_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp_action::Server<ExecuteTask>::SharedPtr action_server_;
  rclcpp_action::Client<SkillCommand>::SharedPtr skill_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
  BT::BehaviorTreeFactory factory_;

  std::atomic<bool> cancel_requested_{ false };
  std::atomic<bool> busy_{ false };
  std::mutex worker_mutex_;
  std::thread worker_;
};
}  // namespace exp6

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<exp6::MissionServer>();
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
    node->shutdown();
    node.reset();
  }
  catch (const std::exception& exc)
  {
    std::fprintf(stderr, "mission_server failed: %s\n", exc.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
