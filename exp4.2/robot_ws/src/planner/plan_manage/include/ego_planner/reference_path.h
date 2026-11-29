#pragma once
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace ego_planner {
class EGOPlannerManager;

// Reference-path mode of the existing EGO FSM. The adapter owns input and
// ground-route validation; trajectory generation uses the FSM's manager.
class ReferencePathAdapter {
public:
  ReferencePathAdapter(rclcpp::Node::SharedPtr node, EGOPlannerManager &manager);
  ~ReferencePathAdapter();
private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}
