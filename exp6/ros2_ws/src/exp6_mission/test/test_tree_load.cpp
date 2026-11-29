#include <gtest/gtest.h>

#include <filesystem>
#include <memory>
#include <string>

#include <behaviortree_cpp_v3/bt_factory.h>

#include "exp6_mission/check_flag.hpp"
#include "exp6_mission/mission_context.hpp"
#include "exp6_mission/recovery_fallback.hpp"
#include "exp6_mission/retry_if_retryable.hpp"
#include "exp6_mission/skill_action_node.hpp"

TEST(TreeLoad, LoadsPickPlaceXml)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<exp6::SkillActionNode>("Skill");
  factory.registerNodeType<exp6::RetryIfRetryable>("RetryIfRetryable");
  factory.registerNodeType<exp6::RecoveryFallback>("RecoveryFallback");
  factory.registerNodeType<exp6::CheckFlag>("CheckFlag");
  factory.registerNodeType<exp6::CheckErrorCode>("CheckErrorCode");

  const auto xml = std::filesystem::path(__FILE__).parent_path().parent_path() /
                   "bt" / "pick_place.xml";
  ASSERT_TRUE(std::filesystem::exists(xml));
  factory.registerBehaviorTreeFromFile(xml.string());

  auto blackboard = BT::Blackboard::create();
  auto context = std::make_shared<exp6::MissionContext>();
  blackboard->set("mission_context", context);
  blackboard->set("task_id", std::string("test"));
  blackboard->set("target_color", std::string("red"));
  blackboard->set("place", true);
  blackboard->set("observe_params", std::string("{}"));
  blackboard->set("bin_params", std::string("{}"));
  for (const auto& skill : { "navigate_observe", "observe", "plan_stance",
                             "navigate_stance", "revalidate", "grasp",
                             "retreat", "navigate_bin", "place", "verify",
                             "stop" })
  {
    blackboard->set("timeout_" + std::string(skill), 10.0);
    blackboard->set("retry_" + std::string(skill), 1);
  }

  auto tree = factory.createTree("PickPlace", blackboard);
  ASSERT_NE(tree.rootNode(), nullptr);
  EXPECT_GT(tree.nodes.size(), 10U);
}
