// PeopleStop 플러그인 시험: 가짜 controller를 품고 scan · 자세를 직접 넣어 감속 · 정지 · 넘기기를 본다
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "pode_people_stop/people_stop.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace
{

constexpr char kName[] = "FollowPath";

class FakeController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, std::string n,
    std::shared_ptr<tf2_ros::Buffer>, std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override
  {
    name = n;
  }
  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}
  void setPlan(const nav_msgs::msg::Path & path) override {plan_size = path.poses.size();}
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped &, const geometry_msgs::msg::Twist &,
    nav2_core::GoalChecker *) override
  {
    geometry_msgs::msg::TwistStamped out;
    out.twist.linear.x = 0.12;
    out.twist.angular.z = 0.3;
    return out;
  }
  bool cancel() override {++cancels; return true;}
  void setSpeedLimit(const double & s, const bool &) override {speed_limit = s;}
  void reset() override {++resets;}

  std::string name;
  std::size_t plan_size{0};
  int cancels{0};
  int resets{0};
  double speed_limit{0.0};
};

// 가짜를 끼우고 scan을 콜백 없이 넣는다
class Testable : public pode_people_stop::PeopleStop
{
public:
  std::shared_ptr<FakeController> fake = std::make_shared<FakeController>();

  void feed(const sensor_msgs::msg::LaserScan & scan)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = std::make_shared<sensor_msgs::msg::LaserScan>(scan);
    scan_new_ = true;
    scan_received_ = clock_->now().seconds();
  }
  bool waiting() const {return last_wait_;}

protected:
  nav2_core::Controller::Ptr createInner(const std::string &) override {return fake;}
};

class PeopleStopTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("people_stop_test");
    node->declare_parameter(std::string(kName) + ".people.inner_controller",
      std::string("fake::Fake"));
    node->declare_parameter(std::string(kName) + ".people.peers_topic", std::string(""));
    tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    setPose(0.0, 0.0);
    // 라이다는 몸 중심에 있다고 친다
    geometry_msgs::msg::TransformStamped laser;
    laser.header.frame_id = "base_footprint";
    laser.child_frame_id = "laser";
    laser.transform.rotation.w = 1.0;
    tf->setTransform(laser, "test", true);
    stop.configure(node, kName, tf, nullptr);
    stop.activate();
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    for (int i = 0; i <= 20; ++i) {
      geometry_msgs::msg::PoseStamped p;
      p.pose.position.x = 0.05 * i;
      path.poses.push_back(p);
    }
    stop.setPlan(path);
  }

  void setPose(double x, double y)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "base_footprint";
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.rotation.w = 1.0;
    tf->setTransform(t, "test", true);
  }

  // 앞쪽 반 바퀴 빔에서 (cx, cy) 반지름 r 원에 닿는 빔만 거리, 나머지는 무한
  static sensor_msgs::msg::LaserScan scanWithDisc(double cx, double cy, double r)
  {
    sensor_msgs::msg::LaserScan s;
    s.header.frame_id = "laser";
    s.angle_min = -M_PI;
    s.angle_increment = 2.0 * M_PI / 640.0;
    s.range_min = 0.05;
    s.range_max = 8.0;
    for (int i = 0; i < 640; ++i) {
      const double a = s.angle_min + i * s.angle_increment;
      const double dx = std::cos(a), dy = std::sin(a);
      // 광선과 원의 첫 교점
      const double b = dx * cx + dy * cy;
      const double c = cx * cx + cy * cy - r * r;
      const double disc = b * b - c;
      float range = std::numeric_limits<float>::infinity();
      if (disc >= 0.0 && b - std::sqrt(disc) > 0.0) {
        range = static_cast<float>(b - std::sqrt(disc));
      }
      s.ranges.push_back(range);
    }
    return s;
  }

  geometry_msgs::msg::TwistStamped step()
  {
    return stop.computeVelocityCommands(geometry_msgs::msg::PoseStamped(),
             geometry_msgs::msg::Twist(), nullptr);
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  std::shared_ptr<tf2_ros::Buffer> tf;
  Testable stop;
};

}  // namespace

TEST_F(PeopleStopTest, InnerGetsTheSameNameAndPlan)
{
  EXPECT_EQ(stop.fake->name, kName);
  EXPECT_EQ(stop.fake->plan_size, 21u);
  stop.setSpeedLimit(0.05, false);
  EXPECT_DOUBLE_EQ(stop.fake->speed_limit, 0.05);
  EXPECT_TRUE(stop.cancel());
  EXPECT_EQ(stop.fake->cancels, 1);
}

TEST_F(PeopleStopTest, PassesTheCommandWhenThePathIsClear)
{
  stop.feed(scanWithDisc(5.0, 5.0, 0.04));
  const auto cmd = step();
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.12);
  EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.3);
  EXPECT_FALSE(stop.waiting());
}

TEST_F(PeopleStopTest, HoldsWithoutAScan)
{
  const auto cmd = step();
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
  EXPECT_EQ(cmd.twist.angular.z, 0.0);
  EXPECT_FALSE(stop.waiting());
}

TEST_F(PeopleStopTest, SlowsForAPersonInTheSlowZone)
{
  // 중심 0.34 m, 가까운 면 0.30 m: 몸 앞면에서 0.26 m
  stop.feed(scanWithDisc(0.34, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.34, 0.0, 0.04));
  const auto cmd = step();
  EXPECT_GT(cmd.twist.linear.x, 0.0);
  EXPECT_LT(cmd.twist.linear.x, 0.12);
  EXPECT_NEAR(cmd.twist.angular.z / cmd.twist.linear.x, 0.3 / 0.12, 1e-9);
  EXPECT_FALSE(stop.waiting());
}

TEST_F(PeopleStopTest, StopsForAPersonCloseAheadAndWaits)
{
  // 가까운 면 0.16 m: 몸 앞면에서 0.12 m(정지 0.15 m 안)
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  const auto cmd = step();
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
  EXPECT_EQ(cmd.twist.angular.z, 0.0);
  EXPECT_TRUE(stop.waiting());
  stop.reset();
  EXPECT_FALSE(stop.waiting());
  EXPECT_EQ(stop.fake->resets, 1);
}

TEST_F(PeopleStopTest, IgnoresAPersonBesideThePath)
{
  stop.feed(scanWithDisc(0.20, 0.16, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.16, 0.04));
  const auto cmd = step();
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.12);
}

TEST_F(PeopleStopTest, ConfigureNeedsAnInnerController)
{
  auto other = std::make_shared<rclcpp_lifecycle::LifecycleNode>("people_stop_conf");
  pode_people_stop::PeopleStop bare;
  EXPECT_THROW(bare.configure(other, kName, tf, nullptr), std::runtime_error);
}

// aisle 트랙과의 약속(12-05 주 세션): 켜져 있는 동안 5 Hz로 늘(참이든 거짓이든) 내고 RELIABLE · VOLATILE이다
TEST_F(PeopleStopTest, PublishesTheWaitSignalAtFiveHertzWhileActiveReliableAndVolatile)
{
  auto listener = std::make_shared<rclcpp::Node>("people_wait_listener");
  std::vector<bool> got;
  std::mutex got_mutex;
  auto sub = listener->create_subscription<std_msgs::msg::Bool>(
    "/people_wait", rclcpp::QoS(10).reliable().durability_volatile(),
    [&](std_msgs::msg::Bool::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(got_mutex);
      got.push_back(m->data);
    });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  exec.add_node(listener);
  auto spin_for = [&](double s) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(s);
      while (std::chrono::steady_clock::now() < end) {
        exec.spin_some(std::chrono::milliseconds(10));
      }
    };
  auto take = [&]() {
      std::lock_guard<std::mutex> lock(got_mutex);
      auto out = got;
      got.clear();
      return out;
    };
  spin_for(0.5);  // 발견
  take();
  spin_for(2.0);  // 비었을 때도 거짓을 낸다
  const auto clear = take();
  EXPECT_GE(clear.size(), 9u);  // 2 s x 5 Hz = 10
  EXPECT_LE(clear.size(), 11u);
  for (bool b : clear) {
    EXPECT_FALSE(b);
  }

  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  ASSERT_TRUE(stop.waiting());
  spin_for(0.5);
  const auto held = take();
  ASSERT_FALSE(held.empty());
  EXPECT_TRUE(held.back());

  const auto pubs = node->get_publishers_info_by_topic("/people_wait");
  ASSERT_EQ(pubs.size(), 1u);
  EXPECT_EQ(pubs[0].qos_profile().reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(pubs[0].qos_profile().durability(), rclcpp::DurabilityPolicy::Volatile);
  // depth는 그래프 정보에 실리지 않아(늘 0) 여기서 보지 않는다. 코드는 QoS(10)이다

  // 꺼지면(deactivate) 내지 않는다
  stop.deactivate();
  spin_for(0.3);
  take();
  spin_for(1.0);
  EXPECT_TRUE(take().empty());
}
