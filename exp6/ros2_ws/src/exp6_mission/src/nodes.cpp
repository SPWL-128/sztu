#include "exp6_mission/check_flag.hpp"
#include "exp6_mission/recovery_fallback.hpp"
#include "exp6_mission/retry_if_retryable.hpp"

namespace exp6
{
BT::NodeStatus RetryIfRetryable::tick()
{
  if (!getInput("max_retries", max_retries_))
  {
    max_retries_ = 0;
  }
  if (!started_)
  {
    started_ = true;
    retries_ = 0;
  }
  const BT::NodeStatus status = child()->executeTick();
  if (status == BT::NodeStatus::RUNNING)
  {
    return BT::NodeStatus::RUNNING;
  }
  if (status == BT::NodeStatus::SUCCESS)
  {
    started_ = false;
    return BT::NodeStatus::SUCCESS;
  }

  const auto context = mission_context_from(config());
  SkillFailure error;
  if (context)
  {
    error = context->last_error();
  }
  if (error.retryable && retries_ < max_retries_)
  {
    retries_ += 1;
    if (context)
    {
      context->on_retry(name(), retries_, max_retries_, error.code);
    }
    child()->halt();
    return BT::NodeStatus::RUNNING;
  }
  started_ = false;
  return BT::NodeStatus::FAILURE;
}

void RetryIfRetryable::halt()
{
  started_ = false;
  retries_ = 0;
  BT::DecoratorNode::halt();
}

BT::NodeStatus RecoveryFallback::tick()
{
  if (children().size() < 2)
  {
    return BT::NodeStatus::FAILURE;
  }
  if (!in_fallback_)
  {
    const BT::NodeStatus primary = children().at(0)->executeTick();
    if (primary == BT::NodeStatus::RUNNING ||
        primary == BT::NodeStatus::SUCCESS)
    {
      return primary;
    }
    const auto context = mission_context_from(config());
    if (context)
    {
      context->on_fallback(name(), context->last_error().code);
    }
    in_fallback_ = true;
  }
  return children().at(1)->executeTick();
}

void RecoveryFallback::halt()
{
  in_fallback_ = false;
  BT::ControlNode::halt();
}

BT::NodeStatus CheckFlag::tick()
{
  std::string flag;
  if (!getInput("flag", flag))
  {
    return BT::NodeStatus::FAILURE;
  }
  bool value = false;
  try
  {
    if (!config().blackboard->get(flag, value))
    {
      return BT::NodeStatus::FAILURE;
    }
  }
  catch (const std::exception&)
  {
    return BT::NodeStatus::FAILURE;
  }
  return value ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::NodeStatus CheckErrorCode::tick()
{
  std::string code;
  if (!getInput("code", code))
  {
    return BT::NodeStatus::FAILURE;
  }
  const auto context = mission_context_from(config());
  if (!context)
  {
    return BT::NodeStatus::FAILURE;
  }
  return context->last_error().code == code ? BT::NodeStatus::SUCCESS
                                            : BT::NodeStatus::FAILURE;
}
}  // namespace exp6
