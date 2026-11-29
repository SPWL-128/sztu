#pragma once

#include <behaviortree_cpp_v3/control_node.h>

#include "bt_helpers.hpp"

namespace exp6
{
class RecoveryFallback : public BT::ControlNode
{
public:
  RecoveryFallback(const std::string& name,
                   const BT::NodeConfiguration& config)
    : BT::ControlNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
  void halt() override;

private:
  bool in_fallback_{ false };
};
}  // namespace exp6
