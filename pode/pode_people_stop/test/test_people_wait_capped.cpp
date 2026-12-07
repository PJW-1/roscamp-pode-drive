// 12-07: 사람 앞 상한 표지(PeopleWaitCapped)와 그 문을 넣은 NavigateToPose 트리.
// 트리는 저장소의 트리 파일(원래)과 launch가 쓰는 tree_with_people_cap으로 만든 사본(상한)이다.
// 복구 노드 · 오류 코드 조건은 Nav2 Jazzy 라이브러리 그대로, 서버를 부르는 노드만 가짜로 바꾼다
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/utils/shared_library.h"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "pode_people_stop/people_wait_capped_condition.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace
{
using FollowPathResult = nav2_msgs::action::FollowPath::Result;
using Code = FollowPathResult::_error_code_type;

struct Counts
{
  int follow{0};
  int clear{0};
  int wait{0};
  int plan{0};
};

class CapTree : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("cap_tree_test");
    pub_node = std::make_shared<rclcpp::Node>("cap_tree_marker");
    for (const char * lib : {"nav2_recovery_node_bt_node", "nav2_pipeline_sequence_bt_node",
        "nav2_round_robin_node_bt_node", "nav2_rate_controller_bt_node",
        "nav2_would_a_controller_recovery_help_condition_bt_node",
        "nav2_would_a_planner_recovery_help_condition_bt_node"})
    {
      factory.registerFromPlugin(BT::SharedLibrary::getOSName(lib));
    }
    factory.registerNodeType<pode_people_stop::PeopleWaitCapped>("PeopleWaitCapped");
    const BT::PortsList selector = {BT::OutputPort<std::string>("selected_controller"),
      BT::OutputPort<std::string>("selected_planner"),
      BT::InputPort<std::string>("default_controller"),
      BT::InputPort<std::string>("default_planner"), BT::InputPort<std::string>("topic_name")};
    auto ok = [](BT::TreeNode &) {return BT::NodeStatus::SUCCESS;};
    factory.registerSimpleAction("ControllerSelector", ok, selector);
    factory.registerSimpleAction("PlannerSelector", ok, selector);
    factory.registerSimpleAction("ComputePathToPose",
      [this](BT::TreeNode & n) {
        ++counts.plan;
        n.setOutput<Code>("error_code_id", plan_code);
        return plan_code == 0 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      },
      {BT::InputPort<std::string>("goal"), BT::OutputPort<std::string>("path"),
        BT::InputPort<std::string>("planner_id"), BT::InputPort<std::string>("server_name"),
        BT::InputPort<std::string>("server_timeout"), BT::OutputPort<Code>("error_code_id")});
    factory.registerSimpleAction("FollowPath",
      [this](BT::TreeNode & n) {
        ++counts.follow;
        n.setOutput<Code>("error_code_id", follow_code);
        return BT::NodeStatus::FAILURE;
      },
      {BT::InputPort<std::string>("path"), BT::InputPort<std::string>("controller_id"),
        BT::InputPort<std::string>("goal_checker_id"), BT::OutputPort<Code>("error_code_id")});
    factory.registerSimpleAction("ClearEntireCostmap",
      [this](BT::TreeNode &) {
        ++counts.clear;
        return BT::NodeStatus::SUCCESS;
      },
      {BT::InputPort<std::string>("service_name"), BT::InputPort<std::string>("server_timeout")});
    factory.registerSimpleAction("Wait",
      [this](BT::TreeNode &) {
        ++counts.wait;
        return BT::NodeStatus::SUCCESS;
      },
      {BT::InputPort<std::string>("wait_duration")});
    factory.registerSimpleCondition("GoalUpdated",
      [](BT::TreeNode &) {return BT::NodeStatus::FAILURE;});
  }

  // 표지를 내고(nullopt면 내지 않음) 트리를 끝까지 돌린다
  BT::NodeStatus run(const std::string & file, std::optional<bool> marker)
  {
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub;
    if (marker) {
      pub = pub_node->create_publisher<std_msgs::msg::Bool>(
        "people_wait_cap", rclcpp::QoS(1).reliable().transient_local());
      std_msgs::msg::Bool msg;
      msg.data = *marker;
      pub->publish(msg);
    }
    auto bb = BT::Blackboard::create();
    bb->set<rclcpp::Node::SharedPtr>("node", node);
    bb->set<Code>("follow_path_error_code", FollowPathResult::NONE);
    bb->set<Code>("compute_path_error_code", FollowPathResult::NONE);
    auto tree = factory.createTreeFromFile(file, bb);
    // TRANSIENT_LOCAL 값이 구독자에 닿을 때까지(트리 tick이 가져간다)
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return tree.tickWhileRunning(std::chrono::milliseconds(1));
  }

  rclcpp::Node::SharedPtr node;
  rclcpp::Node::SharedPtr pub_node;
  BT::BehaviorTreeFactory factory;
  Counts counts;
  Code follow_code{FollowPathResult::PATIENCE_EXCEEDED};
  Code plan_code{0};
};

const std::string kKeep = std::string(BT_DIR) +
  "/navigate_to_pose_w_replanning_and_recovery_goal_keep.xml";
const std::string kKeepCap = std::string(CAP_DIR) +
  "/navigate_to_pose_w_replanning_and_recovery_goal_keep.xml";
const std::string kDefault = std::string(BT_DIR) +
  "/navigate_to_pose_w_replanning_and_recovery_goal.xml";
const std::string kDefaultCap = std::string(CAP_DIR) +
  "/navigate_to_pose_w_replanning_and_recovery_goal.xml";

// 12-06 G10 상한 칸 로그와 같은 차례: 바깥 7번 x 안쪽 2번 = FollowPath 14번, Wait 5 s 셋
void expectFullRecovery(const Counts & c)
{
  EXPECT_EQ(c.follow, 14);
  EXPECT_EQ(c.wait, 3);
  EXPECT_EQ(c.clear, 7 + 3 * 2);  // 안쪽 지도 지우기 7번 + 바깥 지우기 차례 셋 x 2
}

}  // namespace

TEST_F(CapTree, TheKeepTreeRecoversAPatienceFailureSixTimesEvenWithTheMarker)
{
  EXPECT_EQ(run(kKeep, true), BT::NodeStatus::FAILURE);
  expectFullRecovery(counts);
}

TEST_F(CapTree, WithoutTheMarkerTheCappedTreeRecoversExactlyAsBefore)
{
  for (const auto & [plain, capped] : {std::pair{kKeep, kKeepCap},
      std::pair{kDefault, kDefaultCap}})
  {
    for (std::optional<bool> marker : {std::optional<bool>(), std::optional<bool>(false)}) {
      counts = Counts();
      EXPECT_EQ(run(plain, marker), BT::NodeStatus::FAILURE);
      const Counts before = counts;
      counts = Counts();
      EXPECT_EQ(run(capped, marker), BT::NodeStatus::FAILURE);
      EXPECT_EQ(counts.follow, before.follow) << capped;
      EXPECT_EQ(counts.wait, before.wait) << capped;
      EXPECT_EQ(counts.clear, before.clear) << capped;
      expectFullRecovery(counts);
    }
  }
}

TEST_F(CapTree, OtherControllerFailuresWithoutTheMarkerStillRecover)
{
  follow_code = FollowPathResult::FAILED_TO_MAKE_PROGRESS;
  EXPECT_EQ(run(kKeepCap, false), BT::NodeStatus::FAILURE);
  expectFullRecovery(counts);
}

TEST_F(CapTree, WithTheMarkerTheCappedTreeEndsAtTheFirstFailureWithoutRecovery)
{
  for (const auto & file : {kKeepCap, kDefaultCap}) {
    counts = Counts();
    EXPECT_EQ(run(file, true), BT::NodeStatus::FAILURE) << file;
    EXPECT_EQ(counts.follow, 1) << file;
    EXPECT_EQ(counts.wait, 0) << file;
    EXPECT_EQ(counts.clear, 0) << file;
  }
}

// 12-07 Codex 3번: 표지가 남아 있어도 FollowPath 실패가 아닌 계획 실패는 지금처럼 복구한다
TEST_F(CapTree, WithTheMarkerAPlannerFailureStillRecoversAsBefore)
{
  plan_code = nav2_msgs::action::ComputePathToPose::Result::NO_VALID_PATH;
  EXPECT_EQ(run(kKeep, true), BT::NodeStatus::FAILURE);
  const Counts before = counts;
  ASSERT_GT(before.wait, 0);
  counts = Counts();
  EXPECT_EQ(run(kKeepCap, true), BT::NodeStatus::FAILURE);
  EXPECT_EQ(counts.plan, before.plan);
  EXPECT_EQ(counts.clear, before.clear);
  EXPECT_EQ(counts.wait, before.wait);
  EXPECT_EQ(counts.follow, 0);
}
