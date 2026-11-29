#include <gtest/gtest.h>

#include <memory>
#include <string>

#include <behaviortree_cpp_v3/bt_factory.h>

#include "exp6_mission/bt_helpers.hpp"
#include "exp6_mission/retry_if_retryable.hpp"

namespace
{
class FlakyNode : public BT::SyncActionNode
{
public:
  FlakyNode(const std::string& name, const BT::NodeConfiguration& config)
    : BT::SyncActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<bool>("retryable", true, "") };
  }

  BT::NodeStatus tick() override
  {
    attempts += 1;
    getInput("retryable", retryable);
    const auto context = exp6::mission_context_from(config());
    if (attempts == 1)
    {
      context->set_last_error(
          exp6::SkillFailure{ "GRASP_MISALIGNED", "first", "grasp",
                              retryable });
      return BT::NodeStatus::FAILURE;
    }
    context->clear_last_error();
    return BT::NodeStatus::SUCCESS;
  }

  int attempts{ 0 };
  bool retryable{ true };
};
}  // namespace

TEST(RetryIfRetryable, RetriesRetryableFailure)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<exp6::RetryIfRetryable>("RetryIfRetryable");
  factory.registerNodeType<FlakyNode>("Flaky");
  factory.registerBehaviorTreeFromText(R"(
    <root main_tree_to_execute="T">
      <BehaviorTree ID="T">
        <RetryIfRetryable name="retry" max_retries="1">
          <Flaky/>
        </RetryIfRetryable>
      </BehaviorTree>
    </root>
  )");

  auto blackboard = BT::Blackboard::create();
  auto context = std::make_shared<exp6::MissionContext>();
  blackboard->set("mission_context", context);
  auto tree = factory.createTree("T", blackboard);

  BT::NodeStatus status = BT::NodeStatus::IDLE;
  for (int i = 0; i < 5 && status != BT::NodeStatus::SUCCESS; ++i)
  {
    status = tree.tickRoot();
  }
  EXPECT_EQ(status, BT::NodeStatus::SUCCESS);
}

TEST(RetryIfRetryable, StopsOnNonRetryableFailure)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<exp6::RetryIfRetryable>("RetryIfRetryable");
  factory.registerNodeType<FlakyNode>("Flaky");
  factory.registerBehaviorTreeFromText(R"(
    <root main_tree_to_execute="T2">
      <BehaviorTree ID="T2">
        <RetryIfRetryable name="retry" max_retries="3">
          <Flaky retryable="false"/>
        </RetryIfRetryable>
      </BehaviorTree>
    </root>
  )");

  auto blackboard = BT::Blackboard::create();
  auto context = std::make_shared<exp6::MissionContext>();
  blackboard->set("mission_context", context);
  auto tree = factory.createTree("T2", blackboard);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}
