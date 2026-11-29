#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <behaviortree_cpp_v3/action_node.h>
#include <rclcpp_action/rclcpp_action.hpp>

#include "exp6_interfaces/action/skill_command.hpp"

#include "mission_context.hpp"

namespace exp6
{
class SkillActionNode : public BT::StatefulActionNode
{
public:
  using SkillCommand = exp6_interfaces::action::SkillCommand;
  using GoalHandle = rclcpp_action::ClientGoalHandle<SkillCommand>;

  struct CallState
  {
    std::mutex mutex;
    GoalHandle::SharedPtr goal_handle;
    bool rejected{ false };
    bool result_ready{ false };
    GoalHandle::WrappedResult result;
  };

  SkillActionNode(const std::string& name,
                  const BT::NodeConfiguration& config);
  ~SkillActionNode() override = default;

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::shared_ptr<MissionContext> context() const;
  void cancel_goal();
  void finish_failure(const std::string& code, const std::string& detail,
                      bool retryable);

  std::shared_ptr<MissionContext> context_;
  std::shared_ptr<CallState> call_;
  std::string skill_;
  std::string params_;
  std::string output_key_{ "skill_result" };
  double timeout_s_{ 0.0 };
  bool has_timeout_{ false };
  bool entered_{ false };
  std::chrono::steady_clock::time_point deadline_;
};
}  // namespace exp6
