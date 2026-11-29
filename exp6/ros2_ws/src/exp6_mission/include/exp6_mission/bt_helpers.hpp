#pragma once

#include <memory>

#include <behaviortree_cpp_v3/bt_factory.h>

#include "mission_context.hpp"

namespace exp6
{
inline std::shared_ptr<MissionContext>
mission_context_from(const BT::NodeConfiguration& config)
{
  std::shared_ptr<MissionContext> context;
  if (!config.blackboard->get("mission_context", context))
  {
    return nullptr;
  }
  return context;
}
}  // namespace exp6
