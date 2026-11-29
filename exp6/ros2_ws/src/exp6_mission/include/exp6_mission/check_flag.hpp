#pragma once

#include <string>

#include <behaviortree_cpp_v3/condition_node.h>

namespace exp6
{
class CheckFlag : public BT::ConditionNode
{
public:
  CheckFlag(const std::string& name, const BT::NodeConfiguration& config)
    : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::string>("flag") };
  }

protected:
  BT::NodeStatus tick() override;
};

class CheckErrorCode : public BT::ConditionNode
{
public:
  CheckErrorCode(const std::string& name,
                 const BT::NodeConfiguration& config)
    : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::string>("code") };
  }

protected:
  BT::NodeStatus tick() override;
};
}  // namespace exp6
