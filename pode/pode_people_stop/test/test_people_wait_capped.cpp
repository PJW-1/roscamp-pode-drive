// 12-07: 사람 앞 상한 표지(PeopleWaitCapped)와 그 문을 넣은 NavigateToPose 트리.
// 트리는 저장소의 트리 파일(원래)과 launch가 쓰는 tree_with_people_cap으로 만든 사본(상한)이다.
// 복구 노드 · 오류 코드 조건은 Nav2 Jazzy 라이브러리 그대로, 서버를 부르는 노드만 가짜로 바꾼다
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <functional>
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
        const Code code = plan_fail_from > 0 && counts.plan >= plan_fail_from ?
        nav2_msgs::action::ComputePathToPose::Result::NO_VALID_PATH : plan_code;
        if (code != 0 && on_plan_fail) {
          on_plan_fail();
        }
        n.setOutput<Code>("error_code_id", code);
        return code == 0 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      },
      {BT::InputPort<std::string>("goal"), BT::OutputPort<std::string>("path"),
        BT::InputPort<std::string>("planner_id"), BT::InputPort<std::string>("server_name"),
        BT::InputPort<std::string>("server_timeout"), BT::OutputPort<Code>("error_code_id")});
    factory.registerSimpleAction("FollowPath",
      [this](BT::TreeNode & n) {
        ++counts.follow;
        if (on_follow) {
          on_follow();
        }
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
    const auto t0 = std::chrono::steady_clock::now();
    const auto status = tree.tickWhileRunning(std::chrono::milliseconds(1));
    tick_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (late.joinable()) {
      late.join();
    }
    return status;
  }

  // 표지를 delay_ms 뒤에 낸다(실패 결과보다 늦게 닿는 표지)
  void publishLater(int delay_ms)
  {
    late_pub = pub_node->create_publisher<std_msgs::msg::Bool>(
      "people_wait_cap", rclcpp::QoS(1).reliable().transient_local());
    late = std::thread([this, delay_ms]() {
          std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
          std_msgs::msg::Bool msg;
          msg.data = true;
          late_pub->publish(msg);
        });
  }

  void TearDown() override
  {
    if (late.joinable()) {
      late.join();
    }
  }

  rclcpp::Node::SharedPtr node;
  rclcpp::Node::SharedPtr pub_node;
  BT::BehaviorTreeFactory factory;
  Counts counts;
  Code follow_code{FollowPathResult::PATIENCE_EXCEEDED};
  Code plan_code{0};
  int plan_fail_from{0};  // 0이 아니면 이 번째 계획부터 NO_VALID_PATH
  std::function<void()> on_follow;
  std::function<void()> on_plan_fail;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr late_pub;
  std::thread late;
  double tick_s{0.0};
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
  EXPECT_EQ(run(kKeep, false), BT::NodeStatus::FAILURE);
  const double plain_s = tick_s;
  counts = Counts();
  EXPECT_EQ(run(kKeepCap, false), BT::NodeStatus::FAILURE);
  expectFullRecovery(counts);
  // 상한 실패 코드가 아니면 표지를 기다리지 않는다(12-07 Codex 2회차 P2: 표지 없을 때 지연)
  EXPECT_LT(tick_s, plain_s + 0.1) << "plain " << plain_s;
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

// 12-07 Codex 2회차 P1(가): 표지가 실패 결과보다 늦게 닿아도(정해진 범위 안) 복구하지 않는다
TEST_F(CapTree, AMarkerArrivingAfterTheFailureStillEndsWithoutRecovery)
{
  for (const auto & file : {kKeepCap, kDefaultCap}) {
    counts = Counts();
    bool once = false;
    on_follow = [&]() {
        if (!once) {
          once = true;
          publishLater(120);
        }
      };
    EXPECT_EQ(run(file, std::nullopt), BT::NodeStatus::FAILURE) << file;
    EXPECT_EQ(counts.follow, 1) << file;
    EXPECT_EQ(counts.clear, 0) << file;
    EXPECT_EQ(counts.wait, 0) << file;
    late_pub.reset();
  }
}

// 12-07 Codex 2회차 P1(나): 같은 goal 안에서 FollowPath 상한 코드가 남은 뒤 계획이 실패하면, 표지가 참이어도
// 계획 실패는 지금처럼 복구한다
TEST_F(CapTree, APlannerFailureAfterAnEarlierFollowPathFailureStillRecoversAsBefore)
{
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub;
  auto run_case = [&](const std::string & file) {
      counts = Counts();
      pub.reset();
      plan_fail_from = 2;  // 첫 계획은 되고 FollowPath가 상한 코드로 실패, 그 뒤 계획부터 실패
      on_plan_fail = [&]() {
          if (!pub) {
            pub = pub_node->create_publisher<std_msgs::msg::Bool>(
              "people_wait_cap", rclcpp::QoS(1).reliable().transient_local());
            std_msgs::msg::Bool msg;
            msg.data = true;
            pub->publish(msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));  // 표지가 닿게
          }
        };
      EXPECT_EQ(run(file, std::nullopt), BT::NodeStatus::FAILURE) << file;
      return counts;
    };
  const Counts before = run_case(kKeep);
  ASSERT_GT(before.wait, 0);
  ASSERT_GE(before.follow, 1);
  const Counts after = run_case(kKeepCap);
  EXPECT_EQ(after.plan, before.plan);
  EXPECT_EQ(after.follow, before.follow);
  EXPECT_EQ(after.clear, before.clear);
  EXPECT_EQ(after.wait, before.wait);
}
