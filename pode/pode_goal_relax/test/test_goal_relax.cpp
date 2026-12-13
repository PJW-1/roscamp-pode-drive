// GoalRelaxPlanner 시험: 시험 전용 가짜 planner(pluginlib로 이름으로 불러옴)가 받은 목표를 길 가운데 점에 남긴다
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "nav2_core/planner_exceptions.hpp"
#include "pode_goal_relax/goal_relax_planner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace
{

constexpr char kName[] = "GridBased";
constexpr char kFake[] = "pode_goal_relax_test::FakeInnerPlanner";

geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw, const std::string & frame = "map")
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = frame;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2.0);
  p.pose.orientation.w = std::cos(yaw / 2.0);
  return p;
}

double yawOf(const geometry_msgs::msg::PoseStamped & p)
{
  const auto & q = p.pose.orientation;
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

struct Rig
{
  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  std::shared_ptr<pode_goal_relax::GoalRelaxPlanner> planner;

  explicit Rig(std::vector<rclcpp::Parameter> params)
  {
    static int count = 0;
    params.emplace_back(std::string(kName) + ".inner_plugin", kFake);
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "goal_relax_test_" + std::to_string(count++),
      rclcpp::NodeOptions().parameter_overrides(params));
    planner = std::make_shared<pode_goal_relax::GoalRelaxPlanner>();
    planner->configure(node, kName, nullptr, nullptr);
    planner->activate();
  }
  ~Rig()
  {
    planner->deactivate();
    planner->cleanup();
  }
  nav_msgs::msg::Path plan(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal)
  {
    return planner->createPlan(start, goal, [] {return false;});
  }
};

rclcpp::Parameter relaxOn() {return rclcpp::Parameter(std::string(kName) + ".relax_heading", true);}

}  // namespace

TEST(GoalRelax, CancelCheckerReachesTheInnerPlanner)
{
  for (bool relax : {false, true}) {
    Rig rig({rclcpp::Parameter(std::string(kName) + ".relax_heading", relax)});
    EXPECT_EQ(rig.planner->createPlan(pose(0, 0, 0), pose(1, 1, -2.0), [] {return true;}).header.frame_id,
      "cancelled") << "relax " << relax;
    EXPECT_EQ(rig.plan(pose(0, 0, 0), pose(1, 1, -2.0)).header.frame_id, "map") << "relax " << relax;
  }
}

TEST(GoalRelax, RelaxOffPassesGoalUnchanged)
{
  Rig rig({});
  const auto path = rig.plan(pose(0, 0, 0), pose(1, 1, -2.0));
  ASSERT_EQ(path.poses.size(), 3u);
  EXPECT_NEAR(yawOf(path.poses[1]), -2.0, 1e-9);  // 받은 목표
  EXPECT_NEAR(yawOf(path.poses[2]), -2.0, 1e-9);
}

TEST(GoalRelax, RelaxOnSendsBearingAndRestoresGoalYaw)
{
  Rig rig({relaxOn()});
  const auto goal = pose(1, 1, -2.0);
  const auto path = rig.plan(pose(0, 0, 0), goal);
  ASSERT_EQ(path.poses.size(), 3u);
  EXPECT_NEAR(yawOf(path.poses[1]), M_PI / 4.0, 1e-9);  // 받은 목표는 bearing
  EXPECT_DOUBLE_EQ(path.poses[1].pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(path.poses[1].pose.position.y, 1.0);
  EXPECT_EQ(path.poses[2].pose.orientation, goal.pose.orientation);  // 마지막 점은 원래 yaw
  EXPECT_EQ(path.poses[2].pose.position, goal.pose.position);
}

TEST(GoalRelax, GoalNearKeepPointKeepsYaw)
{
  Rig rig({relaxOn(),
      rclcpp::Parameter(std::string(kName) + ".keep_heading_points",
      std::vector<double>{5.0, 5.0, 1.03, 1.0})});
  // 0.03 m: 기본 반경 0.05 m 안 → 그대로
  auto path = rig.plan(pose(0, 0, 0), pose(1, 1, -2.0));
  ASSERT_EQ(path.poses.size(), 3u);
  EXPECT_NEAR(yawOf(path.poses[1]), -2.0, 1e-9);
  // 0.1 m: 반경 밖 → 푼다
  path = rig.plan(pose(0, 0, 0), pose(1.1, 1.0, -2.0));
  ASSERT_EQ(path.poses.size(), 3u);
  EXPECT_NEAR(yawOf(path.poses[1]), std::atan2(1.0, 1.1), 1e-9);
}

TEST(GoalRelax, KeepRadiusParameterIsUsed)
{
  Rig rig({relaxOn(),
      rclcpp::Parameter(std::string(kName) + ".keep_heading_points", std::vector<double>{1.1, 1.0}),
      rclcpp::Parameter(std::string(kName) + ".keep_heading_radius", 0.2)});
  const auto path = rig.plan(pose(0, 0, 0), pose(1, 1, -2.0));
  ASSERT_EQ(path.poses.size(), 3u);
  EXPECT_NEAR(yawOf(path.poses[1]), -2.0, 1e-9);
}

TEST(GoalRelax, EmptyInnerPathStaysEmpty)
{
  Rig rig({relaxOn(), rclcpp::Parameter(std::string(kName) + ".fake_empty", true)});
  const auto path = rig.plan(pose(0, 0, 0), pose(1, 1, -2.0));
  EXPECT_TRUE(path.poses.empty());
}

TEST(GoalRelax, StartEqualsGoalKeepsYaw)
{
  Rig rig({relaxOn()});
  const auto path = rig.plan(pose(1, 1, 0.5), pose(1, 1, -2.0));
  ASSERT_EQ(path.poses.size(), 3u);
  EXPECT_NEAR(yawOf(path.poses[1]), -2.0, 1e-9);
  EXPECT_NEAR(yawOf(path.poses[2]), -2.0, 1e-9);
}

TEST(GoalRelax, FrameMismatchDoesNotRelax)
{
  Rig rig({relaxOn()});
  const auto path = rig.plan(pose(0, 0, 0, "odom"), pose(1, 1, -2.0, "map"));
  ASSERT_EQ(path.poses.size(), 3u);
  EXPECT_NEAR(yawOf(path.poses[1]), -2.0, 1e-9);
}

TEST(GoalRelax, InnerExceptionPropagates)
{
  Rig rig({relaxOn(), rclcpp::Parameter(std::string(kName) + ".fake_throw", true)});
  EXPECT_THROW(rig.plan(pose(0, 0, 0), pose(1, 1, -2.0)), nav2_core::NoValidPathCouldBeFound);
}

TEST(GoalRelax, OddKeepPointListIsRejected)
{
  EXPECT_THROW(
    Rig({relaxOn(),
      rclcpp::Parameter(std::string(kName) + ".keep_heading_points",
      std::vector<double>{1.0, 2.0, 3.0})}),
    std::runtime_error);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
