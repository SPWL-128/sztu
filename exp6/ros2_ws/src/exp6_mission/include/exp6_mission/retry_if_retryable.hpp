#pragma once

#include <memory>
#include <string>

#include <behaviortree_cpp_v3/decorator_node.h>

#include "bt_helpers.hpp"

namespace exp6
{
class RetryIfRetryable : public BT::DecoratorNode
{
public:
  RetryIfRetryable(const std::string& name,
                   const BT::NodeConfiguration& config)
    : BT::DecoratorNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<int>("max_retries", 0, "") };
  }

  BT::NodeStatus tick() override;
  void halt() override;

private:
  int max_retries_{ 0 };
  int retries_{ 0 };
  bool started_{ false };
};
}  // namespace exp6
