// PeopleStop 플러그인 시험: 가짜 controller를 품고 scan · 자세를 직접 넣어 감속 · 정지 · 넘기기를 본다
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_core/controller_exceptions.hpp"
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
    if (throw_compute) {
      throw nav2_core::NoValidControl("fake inner failed");
    }
    geometry_msgs::msg::TwistStamped out;
    out.twist.linear.x = 0.12;
    out.twist.angular.z = 0.3;
    return out;
  }
  bool cancel() override {++cancels; return true;}
  void setSpeedLimit(const double & s, const bool &) override {speed_limit = s;}
  void reset() override {++resets;}

  std::string name;
  bool throw_compute{false};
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

  // header 시각이 비었으면 지금 시각을 찍는다
  void feed(const sensor_msgs::msg::LaserScan & scan)
  {
    auto copy = std::make_shared<sensor_msgs::msg::LaserScan>(scan);
    if (copy->header.stamp.sec == 0 && copy->header.stamp.nanosec == 0) {
      copy->header.stamp = clock_->now();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = copy;
    scan_new_ = true;
  }
  bool waiting() const {return last_wait_;}
  bool capped() const {return capped_;}
  // 콜백 없이 판단 결과를 넣는다(age_s 전에 받은 것으로)
  void see(const std::vector<pode_people_stop::VisionDetection> & d, double age_s = 0.0)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    vision_dets_ = d;
    vision_at_ = steadyS() - age_s;
  }
  std::string diag() const {return last_diag_;}
  // 신호 타이머 한 번(내기만 빼고 WaitSignal::tick과 같다)
  std::optional<bool> idle()
  {
    std::lock_guard<std::mutex> lock(signal_->mutex);
    const auto v = idleTick();
    if (v) {
      sig_wait_ = *v;
      sig_at_ = std::chrono::steady_clock::now();
    }
    return v;
  }
  // 신호 타이머가 지금 낼 값
  bool published()
  {
    std::lock_guard<std::mutex> lock(signal_->mutex);
    return signal_->current(std::chrono::steady_clock::now());
  }
  using pode_people_stop::PeopleStop::peerCircles;

protected:
  nav2_core::Controller::Ptr createInner(const std::string &) override {return fake;}
};

// 앞쪽 반 바퀴 빔에서 (cx, cy) 반지름 r 원에 닿는 빔만 거리, 나머지는 무한
sensor_msgs::msg::LaserScan discScan(double cx, double cy, double r)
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
    declareMore();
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

  // configure 전에 파라미터를 더 넣는다(아래 고정 띠 시험)
  virtual void declareMore() {}

  // 사람 (cx, cy)의 scan을 0.1 s마다 넣으며 s 동안 계산한다. 마지막 명령을 돌려준다
  geometry_msgs::msg::TwistStamped feedFor(double s, double cx, double cy)
  {
    geometry_msgs::msg::TwistStamped cmd;
    for (int i = 0; i < static_cast<int>(s * 10.0 + 0.5); ++i) {
      stop.feed(scanWithDisc(cx, cy, 0.04));
      cmd = step();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return cmd;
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

  static sensor_msgs::msg::LaserScan scanWithDisc(double cx, double cy, double r)
  {
    return discScan(cx, cy, r);
  }

  geometry_msgs::msg::TwistStamped step(const geometry_msgs::msg::Twist & velocity = {})
  {
    return stop.computeVelocityCommands(geometry_msgs::msg::PoseStamped(), velocity, nullptr);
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
  stop.reset();  // 기다리던 중의 reset은 지켜보기로 넘어간다(아래 AfterACancel... 시험)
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
  spin_for(0.2);
  const auto held = take();
  ASSERT_FALSE(held.empty());
  EXPECT_TRUE(held.front());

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

// ---- 12-05 Codex 1회차 지적: 볼 수 없으면 서고, 옛 scan · 되풀이 scan을 새 것으로 치지 않는다 ----
TEST_F(PeopleStopTest, HoldsWhenTheScanCannotBePlacedOnTheMap)
{
  auto scan = scanWithDisc(5.0, 5.0, 0.04);
  scan.header.frame_id = "laser_without_tf";
  stop.feed(scan);
  step();
  stop.feed(scan);
  const auto cmd = step();
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
  EXPECT_EQ(cmd.twist.angular.z, 0.0);
}

TEST_F(PeopleStopTest, HoldsWhenTheScanIsOlderThanTheTimeout)
{
  auto scan = scanWithDisc(5.0, 5.0, 0.04);
  scan.header.stamp = rclcpp::Time(node->get_clock()->now().nanoseconds() - 1000000000LL,
      node->get_clock()->get_clock_type());
  stop.feed(scan);
  const auto cmd = step();
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
}

TEST_F(PeopleStopTest, ARepeatedScanIsNotCountedTwice)
{
  // 정지 거리 안의 사람: 서로 다른 scan 2번이 이어져야 "있음"이다
  auto scan = scanWithDisc(0.20, 0.0, 0.04);
  scan.header.stamp = node->get_clock()->now();
  stop.feed(scan);
  step();
  stop.feed(scan);  // 같은 header 시각
  EXPECT_DOUBLE_EQ(step().twist.linear.x, 0.12);
  scan.header.stamp = node->get_clock()->now();
  stop.feed(scan);
  EXPECT_EQ(step().twist.linear.x, 0.0);
}

TEST_F(PeopleStopTest, HoldsWhenThePathCannotBePlacedOnTheMap)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "frame_without_tf";
  for (int i = 0; i <= 20; ++i) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x = 0.05 * i;
    path.poses.push_back(p);
  }
  stop.setPlan(path);
  stop.feed(scanWithDisc(5.0, 5.0, 0.04));
  step();
  stop.feed(scanWithDisc(5.0, 5.0, 0.04));
  EXPECT_EQ(step().twist.linear.x, 0.0);
}

TEST_F(PeopleStopTest, AOnePointPathStillHasABandAlongTheHeading)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  path.poses.resize(1);
  stop.setPlan(path);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_EQ(step().twist.linear.x, 0.0);
}

class PeopleStopTf : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(PeopleStopTf, DoesNotPlaceAnOldScanWithTheLatestPose)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("people_stop_tf_test");
  node->declare_parameter(std::string(kName) + ".people.inner_controller",
    std::string("fake::Fake"));
  node->declare_parameter(std::string(kName) + ".people.peers_topic", std::string(""));
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  const rclcpp::Time now = node->get_clock()->now();
  geometry_msgs::msg::TransformStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp = now;
  pose.child_frame_id = "base_footprint";
  pose.transform.rotation.w = 1.0;
  tf->setTransform(pose, "test", false);  // 움직이는 자세: 이 시각 하나만 안다
  geometry_msgs::msg::TransformStamped laser;
  laser.header.frame_id = "base_footprint";
  laser.child_frame_id = "laser";
  laser.transform.rotation.w = 1.0;
  tf->setTransform(laser, "test", true);
  Testable stop;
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
  // scan 시각(0.3 s 전, 신선도 안)의 자세를 모른다: 지금 자세로 대신하지 않고 선다
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "laser";
  scan.header.stamp = rclcpp::Time(now.nanoseconds() - 300000000LL, now.get_clock_type());
  scan.angle_min = -M_PI;
  scan.angle_increment = 2.0 * M_PI / 640.0;
  scan.range_min = 0.05;
  scan.range_max = 8.0;
  scan.ranges.assign(640, std::numeric_limits<float>::infinity());
  stop.feed(scan);
  const auto cmd = stop.computeVelocityCommands(geometry_msgs::msg::PoseStamped(),
      geometry_msgs::msg::Twist(), nullptr);
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
  stop.deactivate();
}

// ---- 계산이 멈춘 뒤의 기다림 신호(Codex 1회차 5번) ----
namespace
{
void sleepS(double s)
{
  std::this_thread::sleep_for(std::chrono::duration<double>(s));
}
}  // namespace

TEST_F(PeopleStopTest, AfterACancelTheWaitFollowsTheScansUntilThePathClears)
{
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  ASSERT_TRUE(stop.waiting());
  stop.cancel();
  sleepS(0.3);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_EQ(stop.idle(), std::optional<bool>(true));  // 사람이 아직 있다
  EXPECT_TRUE(stop.published());
  std::optional<bool> last;
  for (int i = 0; i < 13; ++i) {  // 1.3 s 동안 빈 scan
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    last = stop.idle();
    sleepS(0.1);
  }
  EXPECT_EQ(last, std::optional<bool>(false));
  EXPECT_FALSE(stop.published());
}

TEST_F(PeopleStopTest, AfterACancelWithoutScansTheWaitGoesStale)
{
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  ASSERT_TRUE(stop.waiting());
  stop.reset();
  for (int i = 0; i < 9; ++i) {  // 0.9 s 동안 scan 없음: 매길 수 없다
    stop.idle();
    sleepS(0.1);
  }
  EXPECT_EQ(stop.idle(), std::nullopt);
  EXPECT_FALSE(stop.published());
}

TEST_F(PeopleStopTest, AfterACancelTheWaitEndsWhenTheRobotMovesAway)
{
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.cancel();
  sleepS(0.3);
  setPose(-0.10, 0.0);  // 물러났다
  stop.feed(scanWithDisc(0.30, 0.0, 0.04));
  EXPECT_EQ(stop.idle(), std::optional<bool>(false));
  EXPECT_FALSE(stop.published());
}

TEST_F(PeopleStopTest, ACancelWithoutAWaitPublishesFalseAtOnce)
{
  stop.feed(scanWithDisc(5.0, 5.0, 0.04));
  step();
  stop.cancel();
  EXPECT_FALSE(stop.published());
  sleepS(0.3);
  EXPECT_EQ(stop.idle(), std::optional<bool>(false));
}

TEST_F(PeopleStopTest, DeactivateClearsTheWait)
{
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  ASSERT_TRUE(stop.published());
  stop.deactivate();
  EXPECT_FALSE(stop.published());
  stop.activate();
}

// ---- 다른 로봇 빼기(Codex 1회차 7번) ----
TEST(PeopleStopPeers, LeavesOutOnlyLivePodsOtherThanMe)
{
  fleet_interfaces::msg::RobotStatusArray msg;
  auto add = [&msg](const std::string & id, const std::string & kind, const std::string & fault,
      double x) {
      fleet_interfaces::msg::RobotStatus r;
      r.robot_id = id;
      r.kind = kind;
      r.fault = fault;
      r.x = x;
      r.y = 0.0;
      msg.robots.push_back(r);
    };
  add("pode1", "POD", "NONE", 1.0);  // 나
  add("pode2", "POD", "NONE", 2.0);
  add("pode3", "", "RECOVERING", 3.0);
  add("pode4", "POD", "COMM_LOST", 4.0);
  add("pode5", "POD", "OUT_OF_SERVICE", 5.0);
  add("arm1", "ARM", "NONE", 6.0);
  const auto peers = Testable::peerCircles(msg, "pode1", 0.15);
  ASSERT_EQ(peers.size(), 2u);
  EXPECT_DOUBLE_EQ(peers[0].x, 2.0);
  EXPECT_DOUBLE_EQ(peers[1].x, 3.0);
  EXPECT_DOUBLE_EQ(peers[0].r, 0.15);
}

// ---- Codex 2회차 지적 ----
TEST_F(PeopleStopTest, AFailedNewScanHoldsEvenIfTheLastGoodOneIsFresh)
{
  stop.feed(scanWithDisc(5.0, 5.0, 0.04));
  ASSERT_DOUBLE_EQ(step().twist.linear.x, 0.12);
  auto bad = scanWithDisc(5.0, 5.0, 0.04);
  bad.header.frame_id = "laser_without_tf";
  stop.feed(bad);
  EXPECT_EQ(step().twist.linear.x, 0.0);  // 앞 scan은 아직 0.5 s 안이지만 가장 최근 scan을 못 놓았다
  stop.feed(scanWithDisc(5.0, 5.0, 0.04));
  EXPECT_DOUBLE_EQ(step().twist.linear.x, 0.12);  // 다시 놓으면 간다
}

TEST_F(PeopleStopTest, AScanFromTheFutureIsNotFreshAndAClockJumpBackStartsOver)
{
  // 시계가 뒤로 간 뒤처럼: 마지막 scan이 지금보다 5 s 뒤 시각
  auto future = scanWithDisc(5.0, 5.0, 0.04);
  future.header.stamp = rclcpp::Time(node->get_clock()->now().nanoseconds() + 5000000000LL,
      node->get_clock()->get_clock_type());
  stop.feed(future);
  EXPECT_EQ(step().twist.linear.x, 0.0);  // 음수 나이는 신선하지 않다
  // 지금 시각의 scan: 버리지 않고 처음부터 다시 센다
  stop.feed(scanWithDisc(5.0, 5.0, 0.04));
  EXPECT_DOUBLE_EQ(step().twist.linear.x, 0.12);
}

TEST_F(PeopleStopTest, ABlindGapWhileWatchingRestartsTheClearClock)
{
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.cancel();
  for (int i = 0; i < 6; ++i) {  // 0.6 s 빈 띠: 빈 띠 시계가 돈다
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    stop.idle();
    sleepS(0.1);
  }
  for (int i = 0; i < 7; ++i) {  // 0.7 s scan 없음: 볼 수 없다
    stop.idle();
    sleepS(0.1);
  }
  std::optional<bool> v;
  for (int i = 0; i < 5; ++i) {  // 다시 0.5 s 빈 띠: 1 s를 처음부터 센다
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    v = stop.idle();
    sleepS(0.1);
  }
  EXPECT_EQ(v, std::optional<bool>(true));
}

TEST_F(PeopleStopTest, AnotherControllersResetDoesNotClearMyWait)
{
  node->declare_parameter("FollowPathGoal.people.inner_controller", std::string("fake::Fake"));
  node->declare_parameter("FollowPathGoal.people.peers_topic", std::string(""));
  Testable other;
  other.configure(node, "FollowPathGoal", tf, nullptr);
  other.activate();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  step();
  ASSERT_TRUE(stop.published());
  other.reset();
  other.cancel();
  EXPECT_TRUE(stop.published());
  other.deactivate();
  EXPECT_TRUE(stop.published());
  other.cleanup();
}

TEST_F(PeopleStopTf, AResetWithoutAPoseKeepsTheWaitUntilItGoesStale)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("people_stop_tf_reset");
  node->declare_parameter(std::string(kName) + ".people.inner_controller",
    std::string("fake::Fake"));
  node->declare_parameter(std::string(kName) + ".people.peers_topic", std::string(""));
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  geometry_msgs::msg::TransformStamped laser;
  laser.header.frame_id = "base_footprint";
  laser.child_frame_id = "laser";
  laser.transform.rotation.w = 1.0;
  tf->setTransform(laser, "test", true);
  Testable stop;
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
  // 움직이는 자세(동적 TF): scan 시각마다 하나씩
  auto put = [&](const rclcpp::Time & t) {
      geometry_msgs::msg::TransformStamped pose;
      pose.header.frame_id = "map";
      pose.header.stamp = t;
      pose.child_frame_id = "base_footprint";
      pose.transform.rotation.w = 1.0;
      tf->setTransform(pose, "test", false);
    };
  for (int k = 0; k < 2; ++k) {
    const rclcpp::Time t = node->get_clock()->now();
    put(t);
    sensor_msgs::msg::LaserScan s = discScan(0.20, 0.0, 0.04);
    s.header.stamp = t;
    stop.feed(s);
    stop.computeVelocityCommands(geometry_msgs::msg::PoseStamped(), geometry_msgs::msg::Twist(),
      nullptr);
    sleepS(0.02);
  }
  ASSERT_TRUE(stop.waiting());
  tf->clear();  // 자세를 잃었다
  stop.reset();
  EXPECT_TRUE(stop.published());  // 바로 거짓으로 가지 않는다
  for (int i = 0; i < 7; ++i) {
    stop.idle();
    sleepS(0.1);
  }
  EXPECT_FALSE(stop.published());  // 매길 수 없어 0.5 s 신선도로 끝난다
  stop.deactivate();
}

// ---- 기다림 고정 띠(hold_band_on_wait, 12-05 Gazebo p_long 5 실패) ----
// 로봇이 사람 앞에 서 있는 동안 전역 경로가 사람을 비켜 가는 길로 바뀌었고, 새 경로의 띠에서 사람을 놓쳐
// 기다림이 풀렸다(추측). 고정 띠를 켜면 기다림을 시작한 때의 띠로 계속 본다
namespace
{
// (0, 0)에서 (0.1, y)로 꺾어 y 줄을 따라 x 1.0까지 가는 경로(사람 (0.2, 0)을 비켜 간다)
nav_msgs::msg::Path swerve(double y)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  auto add = [&path](double x, double yy) {
      geometry_msgs::msg::PoseStamped p;
      p.pose.position.x = x;
      p.pose.position.y = yy;
      path.poses.push_back(p);
    };
  add(0.0, 0.0);
  for (int i = 0; i <= 18; ++i) {
    add(0.1 + 0.05 * i, y);
  }
  return path;
}
}  // namespace

class PeopleStopHoldTest : public PeopleStopTest
{
protected:
  void declareMore() override
  {
    node->declare_parameter(std::string(kName) + ".people.hold_band_on_wait", true);
  }
};

TEST_F(PeopleStopTest, WithoutHoldAPlanThatSwervesAroundThePersonEndsTheWait)
{
  // 지금 동작(고정 띠 끔): 새 경로의 띠에 사람이 없으면 resume_s 뒤 기다림이 풀린다
  geometry_msgs::msg::TwistStamped cmd;
  cmd = feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  stop.setPlan(swerve(-0.13));
  cmd = feedFor(1.5, 0.20, 0.0);
  EXPECT_FALSE(stop.waiting());
  EXPECT_GT(cmd.twist.linear.x, 0.0);
}

TEST_F(PeopleStopHoldTest, KeepsWaitingOnTheHeldBandWhenThePlanSwervesAroundThePerson)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd = feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  stop.setPlan(swerve(-0.13));
  cmd = feedFor(1.5, 0.20, 0.0);
  EXPECT_TRUE(stop.waiting());
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
  EXPECT_EQ(cmd.twist.angular.z, 0.0);
}

TEST_F(PeopleStopHoldTest, DoesNotGoWhileAPersonIsWithinTheRadiusEvenIfTheHeldBandIsClear)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd = feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  // 사람이 띠 옆으로 비켰다(로봇 중심에서 가까운 면 약 0.15 m): 고정 띠는 비었지만 둘레 반경 안이다
  cmd = feedFor(1.5, 0.12, 0.15);
  EXPECT_TRUE(stop.waiting());
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
  // 멀리 떠났다: resume_s 뒤 간다
  cmd = feedFor(1.5, 5.0, 5.0);
  EXPECT_FALSE(stop.waiting());
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.12);
}

TEST_F(PeopleStopHoldTest, AfterTheWaitTheBandFollowsTheNewPlanAgain)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd = feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  stop.setPlan(swerve(-0.13));
  cmd = feedFor(1.5, 5.0, 5.0);
  ASSERT_FALSE(stop.waiting());
  // 새 경로 위(옛 곧은 띠에서는 옆)의 사람: 감속 구간
  cmd = feedFor(0.2, 0.22, -0.13);
  EXPECT_GT(cmd.twist.linear.x, 0.0);
  EXPECT_LT(cmd.twist.linear.x, 0.12);
}

// ---- 감지 상태 기록(diag_topic) ----
TEST_F(PeopleStopTest, WithoutADiagTopicNothingIsRecorded)
{
  feedFor(0.2, 0.20, 0.0);
  EXPECT_TRUE(stop.diag().empty());
  EXPECT_TRUE(node->get_publishers_info_by_topic("/people_diag").empty());
}

class PeopleStopDiagTest : public PeopleStopTest
{
protected:
  void declareMore() override
  {
    node->declare_parameter(std::string(kName) + ".people.hold_band_on_wait", true);
    node->declare_parameter(std::string(kName) + ".people.diag_topic", std::string("people_diag"));
  }
};

TEST_F(PeopleStopDiagTest, TheDiagLineTellsTheStateTheReasonsTheBandAndThePlan)
{
  auto has = [this](const std::string & part) {
      return stop.diag().find(part) != std::string::npos;
    };
  EXPECT_EQ(node->get_publishers_info_by_topic("/people_diag").size(), 1u);
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  EXPECT_TRUE(has("\"ctl\":\"FollowPath\"")) << stop.diag();
  EXPECT_TRUE(has("\"state\":\"wait\"")) << stop.diag();
  EXPECT_TRUE(has("\"event\":\"wait_start\"")) << stop.diag();
  EXPECT_TRUE(has("\"wait_reason\":\"obstacle\"")) << stop.diag();
  EXPECT_TRUE(has("\"hit\":true")) << stop.diag();
  EXPECT_TRUE(has("\"hold\":true")) << stop.diag();
  EXPECT_TRUE(has("\"around_hit\":true")) << stop.diag();
  EXPECT_TRUE(has("\"plan_seq\":1,")) << stop.diag();
  EXPECT_TRUE(has("\"band\":[[0.0000,0.0000],[0.3400,0.0000]]")) << stop.diag();
  // 기다리는 동안 경로가 바뀌었다: 경로 번호는 오르고 띠는 옛 경로(1번)의 것이다
  stop.setPlan(swerve(-0.13));
  stop.setPlan(swerve(-0.13));  // 같은 경로를 다시 받으면 번호는 그대로
  feedFor(0.1, 0.20, 0.0);
  EXPECT_TRUE(has("\"event\":\"plan\"")) << stop.diag();
  EXPECT_TRUE(has("\"plan_seq\":2,")) << stop.diag();
  EXPECT_TRUE(has("\"band_seq\":1,")) << stop.diag();
  // 두 띠의 판정을 따로 남긴다: 사람은 고정 띠에 있고 새 경로의 띠에는 없다
  EXPECT_TRUE(has("\"held_hit\":true,")) << stop.diag();
  EXPECT_TRUE(has("\"now_hit\":false,")) << stop.diag();
  // 사람이 떠났다: 풀린 까닭이 남고 띠는 새 경로를 따른다
  feedFor(1.5, 5.0, 5.0);
  ASSERT_FALSE(stop.waiting());
  EXPECT_TRUE(has("\"state\":\"go\"")) << stop.diag();
  EXPECT_TRUE(has("\"end_reason\":\"band_and_radius_clear_resume_s\"")) << stop.diag();
  EXPECT_TRUE(has("\"hold\":false")) << stop.diag();
  EXPECT_TRUE(has("\"band_seq\":2,")) << stop.diag();
  EXPECT_TRUE(has("\"wait_reason\":null")) << stop.diag();
}

// ---- 12-05 Codex 검토(고정 띠): 기다리는 동안 지금 경로의 띠도 본다 · 지켜보기 건너뛰기 · 둘레 반경 ----
namespace
{
// (x0, 0)에서 -y로 1 m 가는 경로
nav_msgs::msg::Path southFrom(double x0)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int i = 0; i <= 20; ++i) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x = x0;
    p.pose.position.y = -0.05 * i;
    path.poses.push_back(p);
  }
  return path;
}
}  // namespace

class PeopleStopHoldNoRadiusTest : public PeopleStopTest
{
protected:
  void declareMore() override
  {
    node->declare_parameter(std::string(kName) + ".people.hold_band_on_wait", true);
    // 둘레 검사를 빼고 띠만 본다(사람이 반경 밖에 있을 때와 같다)
    node->declare_parameter(std::string(kName) + ".people.resume_clear_radius_m", 0.0);
  }
};

TEST_F(PeopleStopHoldNoRadiusTest, APersonOnlyInTheNewPlansBandKeepsTheWait)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  // 경로가 바뀌고 사람이 새 경로 위(고정 띠 밖)로 옮겼다: 고정 띠는 비었지만 새 띠에 있다
  stop.setPlan(swerve(-0.13));
  for (int i = 0; i < 15; ++i) {
    stop.feed(scanWithDisc(0.22, -0.13, 0.04));
    const auto cmd = step();
    EXPECT_TRUE(stop.waiting()) << "step " << i;
    EXPECT_EQ(cmd.twist.linear.x, 0.0) << "step " << i;
    sleepS(0.1);
  }
  // 둘 다 비면 resume_s 뒤 간다
  const auto cmd = feedFor(1.5, 5.0, 5.0);
  EXPECT_FALSE(stop.waiting());
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.12);
}

TEST_F(PeopleStopHoldTest, ANewGoalAfterTheRobotMovedWhileWatchingDropsTheHeldBandAndWaitsOnTheNewOne)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  stop.cancel();  // 지켜보기로 넘어간다(기준 자리 (0, 0))
  setPose(-0.10, 0.0);  // 지켜보는 사이 물러났다(kWatchMoveM 넘게). idleTick은 아직 안 돌았다
  stop.setPlan(southFrom(-0.10));  // 새 goal: 남쪽으로
  // 사람은 옛 고정 띠 안(지도 (0.25, 0)), 로봇 둘레 반경 밖, 새 띠 밖. 옛 띠는 버리지만 기다림은 지우지 않는다:
  // 새 띠와 둘레가 resume_s 비어야 간다
  auto cmd = feedFor(0.3, 0.35, 0.0);
  EXPECT_TRUE(stop.waiting());
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
  cmd = feedFor(1.5, 0.35, 0.0);
  EXPECT_FALSE(stop.waiting());
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.12);
}

TEST_F(PeopleStopHoldTest, ANewGoalAfterTheRobotMovedWhileWatchingKeepsWaitingForAPersonOnTheNewBand)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  stop.cancel();
  setPose(-0.10, 0.0);
  stop.setPlan(southFrom(-0.10));
  // 사람은 새 띠 위(지도 (-0.10, -0.33), 감속 구간), 로봇 둘레 반경 밖(가까운 면 0.29 m)
  for (int i = 0; i < 20; ++i) {
    stop.feed(scanWithDisc(0.0, -0.33, 0.04));
    const auto cmd = step();
    EXPECT_TRUE(stop.waiting()) << "step " << i;
    EXPECT_EQ(cmd.twist.linear.x, 0.0) << "step " << i;
    sleepS(0.1);
  }
}

TEST_F(PeopleStopDiagTest, DroppingTheHeldBandAfterAMoveIsLoggedWithTheRealState)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  stop.cancel();
  setPose(-0.10, 0.0);
  stop.setPlan(southFrom(-0.10));
  stop.feed(scanWithDisc(0.35, 0.0, 0.04));
  EXPECT_EQ(step().twist.linear.x, 0.0);
  const std::string line = stop.diag();
  EXPECT_NE(line.find("\"event\":\"watch_moved_drop_band\""), std::string::npos) << line;
  EXPECT_NE(line.find("\"state\":\"wait\""), std::string::npos) << line;
  EXPECT_NE(line.find("\"hold\":false"), std::string::npos) << line;
}

namespace
{
// 사람 둘(반지름 0.04)의 scan: 빔마다 가까운 쪽
sensor_msgs::msg::LaserScan twoDiscScan(double ax, double ay, double bx, double by)
{
  auto a = discScan(ax, ay, 0.04);
  const auto b = discScan(bx, by, 0.04);
  for (std::size_t i = 0; i < a.ranges.size(); ++i) {
    a.ranges[i] = std::min(a.ranges[i], b.ranges[i]);
  }
  return a;
}
}  // namespace

TEST_F(PeopleStopHoldNoRadiusTest, ObjectsInBothBandsKeepTheWaitWhenTheCloserOneAlternates)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  stop.setPlan(swerve(-0.13));
  feedFor(0.3, 5.0, 5.0);  // 처음 사람이 떠났다(거르개가 "없음"이 된다)
  // 고정 띠에만 있는 A(y 0.05)와 새 띠에만 있는 B(y -0.13). 둘 다 늘 있고 더 가까운 쪽이 scan마다 바뀐다
  for (int i = 0; i < 20; ++i) {
    const bool even = i % 2 == 0;
    stop.feed(twoDiscScan(even ? 0.24 : 0.30, 0.05, even ? 0.27 : 0.22, -0.13));
    const auto cmd = step();
    EXPECT_EQ(cmd.twist.linear.x, 0.0) << "step " << i;
    sleepS(0.1);
  }
  EXPECT_TRUE(stop.waiting());
}

TEST_F(PeopleStopHoldTest, TheScanReachCoversTheRadiusWhenTheLidarIsOffCentre)
{
  // 라이다가 몸 중심 뒤 0.55 m에 있다(거리 상한이 라이다 원점 기준이라 둘레 점이 잘리는지 본다)
  geometry_msgs::msg::TransformStamped laser;
  laser.header.frame_id = "base_footprint";
  laser.child_frame_id = "laser";
  laser.transform.translation.x = -0.55;
  laser.transform.rotation.w = 1.0;
  tf->setTransform(laser, "test", true);
  feedFor(0.2, 0.16 + 0.55, 0.0);  // 몸 앞 정지 거리 안
  ASSERT_TRUE(stop.waiting());
  // 띠 옆으로 비켰다: 몸 중심에서 가까운 면 약 0.23 m(반경 0.27 안), 라이다에서는 0.73 m
  const auto cmd = feedFor(1.5, 0.20 + 0.55, 0.18);
  EXPECT_TRUE(stop.waiting());
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
}

// ---- 12-06 둘레 검사의 앞쪽 판(resume_clear_ahead)과 기다림 상한(wait_cap_s): 둘 다 기본 끔 ----
TEST_F(PeopleStopHoldTest, ByDefaultAPersonBesideThePathWithinTheRadiusKeepsTheWait)
{
  // 12-05 p_pass 반복 5 꼴: 옆(가로 0.24 m, 몸 중심에서 가까운 면 약 0.23 m)에 선 사람
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  const auto cmd = feedFor(1.5, 0.12, 0.24);
  EXPECT_TRUE(stop.waiting());
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
}

class PeopleStopHoldAheadTest : public PeopleStopTest
{
protected:
  void declareMore() override
  {
    node->declare_parameter(std::string(kName) + ".people.hold_band_on_wait", true);
    node->declare_parameter(std::string(kName) + ".people.resume_clear_ahead", true);
  }
};

TEST_F(PeopleStopHoldAheadTest, APersonBesideThePathWithinTheRadiusNoLongerKeepsTheWait)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  const auto cmd = feedFor(1.5, 0.12, 0.24);
  EXPECT_FALSE(stop.waiting());
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.12);
}

TEST_F(PeopleStopHoldAheadTest, APersonBehindTheRobotNoLongerKeepsTheWait)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  const auto cmd = feedFor(1.5, -0.15, 0.0);
  EXPECT_FALSE(stop.waiting());
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.12);
}

TEST_F(PeopleStopHoldAheadTest, APersonAheadCloseToThePathStillKeepsTheWait)
{
  // 띠 밖이지만 앞쪽 경로 가까이(가로 0.15 m, 가까운 면 가로 0.11 m < 0.12 m)
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  const auto cmd = feedFor(1.5, 0.12, 0.15);
  EXPECT_TRUE(stop.waiting());
  EXPECT_EQ(cmd.twist.linear.x, 0.0);
}

class PeopleStopCapTest : public PeopleStopTest
{
protected:
  void declareMore() override
  {
    node->declare_parameter(std::string(kName) + ".people.wait_cap_s", 0.5);
    node->declare_parameter(std::string(kName) + ".people.diag_topic", std::string("people_diag"));
  }
};

TEST_F(PeopleStopCapTest, AWaitLongerThanTheCapFailsTheGoalButKeepsStandingAndSignalling)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  // 상한 0.5 s 안: 실패 없이 선다
  EXPECT_EQ(feedFor(0.2, 0.20, 0.0).twist.linear.x, 0.0);
  sleepS(0.3);
  // 상한을 넘었다: 계산은 PatienceExceeded로 끝나고(controller_server가 0 속도를 내고 goal을 실패로 끝낸다)
  // 기다림과 people_wait 참은 그대로다
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_THROW(step(), nav2_core::PatienceExceeded);
  EXPECT_TRUE(stop.waiting());
  EXPECT_TRUE(stop.published());
  EXPECT_NE(stop.diag().find("\"event\":\"wait_cap\""), std::string::npos) << stop.diag();
  EXPECT_NE(stop.diag().find("\"state\":\"wait\""), std::string::npos) << stop.diag();
  // 사람이 떠나도 resume_s가 차기 전에는 계속 실패로 끝낸다(가지 않는다)
  stop.feed(scanWithDisc(5.0, 5.0, 0.04));
  EXPECT_THROW(step(), nav2_core::PatienceExceeded);
  // resume_s 뒤에는 보통대로 간다
  geometry_msgs::msg::TwistStamped cmd;
  bool threw_after_clear = false;
  for (int i = 0; i < 15; ++i) {
    sleepS(0.1);
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    try {
      cmd = step();
    } catch (const nav2_core::PatienceExceeded &) {
      threw_after_clear = !stop.waiting();
    }
  }
  EXPECT_FALSE(threw_after_clear);
  EXPECT_FALSE(stop.waiting());
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.12);
  // 다음 기다림은 상한을 처음부터 센다
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_NO_THROW(step());
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_NO_THROW(step());
  EXPECT_TRUE(stop.waiting());
}

// 12-06 Codex 1회차 1번: Nav2 Jazzy controller_server는 예외 뒤 플러그인의 reset · cancel을 부르지 않는다.
// 상한으로 계산이 끝난 뒤에도 신호 타이머(idleTick)가 기다림과 people_wait 참을 이어 가고 gate가 사람이 떠나는 것을 센다
TEST_F(PeopleStopCapTest, AfterTheCapThrowsTheWaitIsWatchedWithoutResetOrCancel)
{
  feedFor(0.3, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  sleepS(0.4);  // 상한 0.5 s를 넘긴다
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  ASSERT_THROW(step(), nav2_core::PatienceExceeded);
  sleepS(0.3);  // 계산이 멈춘 것으로 보는 kComputeGapS(0.25 s)를 넘긴다
  for (int i = 0; i < 3; ++i) {
    stop.feed(scanWithDisc(0.20, 0.0, 0.04));
    EXPECT_EQ(stop.idle(), std::optional<bool>(true)) << "tick " << i;
    EXPECT_TRUE(stop.published()) << "tick " << i;
    sleepS(0.1);
  }
  // 사람이 떠났다: resume_s 뒤 신호가 거짓이 된다
  std::optional<bool> v;
  for (int i = 0; i < 15 && v != std::optional<bool>(false); ++i) {
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    v = stop.idle();
    sleepS(0.1);
  }
  EXPECT_EQ(v, std::optional<bool>(false));
  EXPECT_FALSE(stop.waiting());
}

// 12-06 Codex 1회차 3번: 품은 controller가 예외를 던져도 gate를 매기고 상한을 본다
TEST_F(PeopleStopTest, AnInnerFailureDuringAWaitStillUpdatesTheGateAndKeepsTheSignal)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  stop.fake->throw_compute = true;
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_THROW(step(), nav2_core::NoValidControl);
  sleepS(0.3);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_EQ(stop.idle(), std::optional<bool>(true));  // 실패 뒤에도 기다림 신호는 참
  // 품은 controller가 계속 실패해도 사람이 떠난 것을 센다
  for (int i = 0; i < 13; ++i) {
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    EXPECT_THROW(step(), nav2_core::NoValidControl);
    sleepS(0.1);
  }
  EXPECT_FALSE(stop.waiting());
}

TEST_F(PeopleStopCapTest, AnInnerFailurePastTheCapReportsTheCap)
{
  feedFor(0.3, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  sleepS(0.4);  // 상한 0.5 s를 넘긴다
  stop.fake->throw_compute = true;
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_THROW(step(), nav2_core::PatienceExceeded);
  EXPECT_TRUE(stop.waiting());
  EXPECT_NE(stop.diag().find("\"event\":\"wait_cap\""), std::string::npos) << stop.diag();
}

TEST_F(PeopleStopTest, WithoutACapALongWaitNeverFailsTheGoal)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  for (int i = 0; i < 12; ++i) {
    stop.feed(scanWithDisc(0.20, 0.0, 0.04));
    EXPECT_NO_THROW(step()) << "step " << i;
    sleepS(0.1);
  }
  EXPECT_TRUE(stop.waiting());
}

// ---- 12-07 상한 표지(cap_topic): 행동 트리가 사람 앞 상한 실패만 복구 없이 끝내게 한다 ----
namespace
{
// 늦게 붙은 TRANSIENT_LOCAL 구독자가 받는 마지막 값(없으면 nullopt)
std::optional<bool> latchedCap(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
  auto listener = std::make_shared<rclcpp::Node>("people_wait_cap_listener");
  std::optional<bool> got;
  auto sub = listener->create_subscription<std_msgs::msg::Bool>(
    "/people_wait_cap", rclcpp::QoS(1).reliable().transient_local(),
    [&](std_msgs::msg::Bool::ConstSharedPtr m) {got = m->data;});
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  exec.add_node(listener);
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(800);
  while (std::chrono::steady_clock::now() < end) {
    exec.spin_some(std::chrono::milliseconds(10));
  }
  return got;
}
}  // namespace

TEST_F(PeopleStopTest, WithoutACapThereIsNoCapMarkerTopic)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  EXPECT_FALSE(stop.capped());
  EXPECT_TRUE(node->get_publishers_info_by_topic("/people_wait_cap").empty());
}

TEST_F(PeopleStopCapTest, TheCapMarkerIsTrueFromTheCapFailureUntilTheWaitEnds)
{
  feedFor(0.2, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  EXPECT_FALSE(stop.capped());  // 기다리기만 해서는 표지가 없다
  EXPECT_EQ(latchedCap(node), std::nullopt);
  const auto pubs = node->get_publishers_info_by_topic("/people_wait_cap");
  ASSERT_EQ(pubs.size(), 1u);
  EXPECT_EQ(pubs[0].qos_profile().reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(pubs[0].qos_profile().durability(), rclcpp::DurabilityPolicy::TransientLocal);
  sleepS(0.4);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  ASSERT_THROW(step(), nav2_core::PatienceExceeded);
  EXPECT_TRUE(stop.capped());
  EXPECT_EQ(latchedCap(node), std::optional<bool>(true));
  // 사람이 떠나 기다림이 풀리면 거짓
  for (int i = 0; i < 15 && stop.waiting(); ++i) {
    sleepS(0.1);
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    try {
      step();
    } catch (const nav2_core::PatienceExceeded &) {
    }
  }
  ASSERT_FALSE(stop.waiting());
  EXPECT_FALSE(stop.capped());
  EXPECT_EQ(latchedCap(node), std::optional<bool>(false));
}

TEST_F(PeopleStopCapTest, TheCapMarkerStaysWhileWatchingAndClearsWhenTheWatchEnds)
{
  feedFor(0.3, 0.20, 0.0);
  sleepS(0.4);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  ASSERT_THROW(step(), nav2_core::PatienceExceeded);
  sleepS(0.3);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_EQ(stop.idle(), std::optional<bool>(true));
  EXPECT_TRUE(stop.capped());
  std::optional<bool> v;
  for (int i = 0; i < 15 && v != std::optional<bool>(false); ++i) {
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    v = stop.idle();
    sleepS(0.1);
  }
  ASSERT_EQ(v, std::optional<bool>(false));
  EXPECT_FALSE(stop.capped());
}

TEST_F(PeopleStopCapTest, DeactivateClearsTheCapMarker)
{
  feedFor(0.3, 0.20, 0.0);
  sleepS(0.4);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  ASSERT_THROW(step(), nav2_core::PatienceExceeded);
  ASSERT_TRUE(stop.capped());
  stop.deactivate();
  EXPECT_FALSE(stop.capped());
}

// ---- 12-07 비전 종류 게이트(vision_kind_gate) ----
namespace
{
// 사람 대역 원기둥(0.20, 0)의 가장 가까운 점: base_footprint (0.16, 0)
std::vector<pode_people_stop::VisionDetection> kindAhead(const std::string & kind, double score = 0.9)
{
  return {{kind, score, 0.16, 0.0}};
}

}  // namespace

class PeopleStopVisionTest : public PeopleStopTest
{
protected:
  void declareMore() override
  {
    node->declare_parameter(std::string(kName) + ".people.vision_kind_gate", true);
    node->declare_parameter(std::string(kName) + ".people.diag_topic", std::string("people_diag"));
  }
  // 띠 안 물체 scan을 넣으며 PatienceExceeded가 날 때까지(최대 s) 계산한다. 난 때까지의 계산 수(안 나면 -1)
  int failAfter(double s)
  {
    for (int i = 0; i < static_cast<int>(s * 10.0 + 0.5); ++i) {
      stop.feed(scanWithDisc(0.20, 0.0, 0.04));
      try {
        step();
      } catch (const nav2_core::PatienceExceeded &) {
        return i + 1;
      }
      sleepS(0.1);
    }
    return -1;
  }
};

TEST_F(PeopleStopTest, WithoutTheVisionGateThereIsNoVisionSubscriptionAndAnObjectStillWaits)
{
  EXPECT_TRUE(node->get_subscriptions_info_by_topic("/vision/detections").empty());
  EXPECT_TRUE(node->get_publishers_info_by_topic("/people_wait_cap").empty());
  stop.see(kindAhead("object"));
  for (int i = 0; i < 12; ++i) {
    stop.feed(scanWithDisc(0.20, 0.0, 0.04));
    EXPECT_NO_THROW(step()) << "step " << i;
    sleepS(0.1);
  }
  EXPECT_TRUE(stop.waiting());
  EXPECT_FALSE(stop.capped());
}

TEST_F(PeopleStopDiagTest, WithoutTheVisionGateTheDiagLineHasNoVisionField)
{
  feedFor(0.3, 0.20, 0.0);
  ASSERT_TRUE(stop.waiting());
  EXPECT_EQ(stop.diag().find("\"vision\""), std::string::npos) << stop.diag();
}

TEST_F(PeopleStopVisionTest, SubscribesToTheDetectionsAndPublishesTheCapMarker)
{
  const auto subs = node->get_subscriptions_info_by_topic("/vision/detections");
  ASSERT_EQ(subs.size(), 1u);
  EXPECT_EQ(subs[0].qos_profile().reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(node->get_publishers_info_by_topic("/people_wait_cap").size(), 1u);
}

TEST_F(PeopleStopVisionTest, AnObjectInTheBandFailsTheGoalAtOnceButKeepsStandingAndSignalling)
{
  stop.see(kindAhead("object"));
  // 기다림이 시작되는 계산(scan 둘째)에서 바로 실패로 끝난다
  EXPECT_EQ(failAfter(1.0), 2);
  EXPECT_TRUE(stop.waiting());
  EXPECT_TRUE(stop.published());
  EXPECT_TRUE(stop.capped());
  // 같은 계산이면 사건은 wait_start가 앞선다. 막음은 vision 칸으로 안다
  EXPECT_NE(stop.diag().find("\"event\":\"wait_start\""), std::string::npos) << stop.diag();
  EXPECT_NE(stop.diag().find("\"vision\":\"object_in_band\""), std::string::npos) << stop.diag();
  // 다시 온 goal도 서 있는 동안은 바로 같은 실패
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_THROW(step(), nav2_core::PatienceExceeded);
  // 물체가 치워져 resume_s가 차면 보통대로 간다
  geometry_msgs::msg::TwistStamped cmd;
  for (int i = 0; i < 15; ++i) {
    sleepS(0.1);
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    try {
      cmd = step();
    } catch (const nav2_core::PatienceExceeded &) {
    }
  }
  EXPECT_FALSE(stop.waiting());
  EXPECT_FALSE(stop.capped());
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.12);
}

TEST_F(PeopleStopVisionTest, TheGateHoldsTheRobotUntilItStandsThenFailsTheGoal)
{
  stop.see(kindAhead("object"));
  geometry_msgs::msg::Twist moving;
  moving.linear.x = 0.04;
  geometry_msgs::msg::Twist turning;
  turning.angular.z = 0.3;
  // 아직 움직이는 동안은 명령 0으로 세우기만 하고 goal을 끝내지 않는다
  for (int i = 0; i < 5; ++i) {
    stop.feed(scanWithDisc(0.20, 0.0, 0.04));
    geometry_msgs::msg::TwistStamped cmd;
    EXPECT_NO_THROW(cmd = step(i < 4 ? moving : turning)) << "step " << i;
    if (i > 0) {
      EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0) << "step " << i;
      EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0) << "step " << i;
    }
    sleepS(0.1);
  }
  ASSERT_TRUE(stop.waiting());
  EXPECT_FALSE(stop.capped());
  EXPECT_EQ(stop.diag().find("\"event\":\"vision_block\""), std::string::npos) << stop.diag();
  // 서면 바로 끝낸다
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_THROW(step(), nav2_core::PatienceExceeded);
  EXPECT_TRUE(stop.capped());
  EXPECT_NE(stop.diag().find("\"event\":\"vision_block\""), std::string::npos) << stop.diag();
}

TEST_F(PeopleStopVisionTest, AnInnerFailureWhileTheGateStopsTheRobotStillEndsAsTheGate)
{
  stop.see(kindAhead("object"));
  geometry_msgs::msg::Twist moving;
  moving.linear.x = 0.04;
  // 기다림이 시작되는 계산(scan 둘째)까지 보통으로 계산한다
  for (int i = 0; i < 2; ++i) {
    stop.feed(scanWithDisc(0.20, 0.0, 0.04));
    EXPECT_NO_THROW(step(moving)) << "step " << i;
    sleepS(0.1);
  }
  ASSERT_TRUE(stop.waiting());
  // 서는 중에 품은 controller가 실패해도 goal을 끝내지 않고 명령 0으로 세운다
  stop.fake->throw_compute = true;
  geometry_msgs::msg::TwistStamped cmd;
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_NO_THROW(cmd = step(moving));
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
  EXPECT_FALSE(stop.capped());
  // 서면 품은 controller 실패보다 게이트가 먼저다
  sleepS(0.1);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_THROW(step(), nav2_core::PatienceExceeded);
  EXPECT_TRUE(stop.capped());
}

TEST_F(PeopleStopVisionTest, ARobotInTheBandFailsTheGoalAtOnce)
{
  stop.see(kindAhead("robot"));
  EXPECT_EQ(failAfter(1.0), 2);
  EXPECT_NE(stop.diag().find("\"vision\":\"robot_in_band\""), std::string::npos) << stop.diag();
}

TEST_F(PeopleStopVisionTest, APersonUnknownLowScoreOrStaleResultKeepsTheWait)
{
  const std::vector<std::pair<std::vector<pode_people_stop::VisionDetection>, double>> cases{
    {kindAhead("person"), 0.0}, {kindAhead("unknown", 0.0), 0.0}, {kindAhead("object", 0.3), 0.0},
    {kindAhead("object"), 0.8}, {{{"camera_lost", 0.0, 0.0, 0.0}}, 0.0}};
  for (const auto & [dets, age] : cases) {
    stop.deactivate();
    stop.activate();
    stop.see(dets, age);
    // 나이 든 결과는 시간이 가며 더 낡는다: 1 s 동안 막지 않는다
    EXPECT_EQ(failAfter(1.0), -1) << dets[0].class_id << " age " << age;
    EXPECT_TRUE(stop.waiting()) << dets[0].class_id;
    EXPECT_FALSE(stop.capped());
  }
}

TEST_F(PeopleStopVisionTest, AnObjectSeenOnlyAfterTheWaitStartedStillFailsTheGoal)
{
  EXPECT_EQ(failAfter(0.3), -1);
  ASSERT_TRUE(stop.waiting());
  // 아직 받은 결과가 없다: 끊김과 같다
  EXPECT_NE(stop.diag().find("\"vision\":\"stale\""), std::string::npos) << stop.diag();
  stop.see(kindAhead("object"));
  EXPECT_EQ(failAfter(0.3), 1);
  EXPECT_NE(stop.diag().find("\"event\":\"vision_block\""), std::string::npos) << stop.diag();
}

TEST_F(PeopleStopVisionTest, TheDetectionsTopicReachesTheGate)
{
  auto talker = std::make_shared<rclcpp::Node>("vision_talker");
  auto pub = talker->create_publisher<vision_msgs::msg::Detection3DArray>(
    "/vision/detections", rclcpp::QoS(5));
  vision_msgs::msg::Detection3DArray msg;
  msg.header.frame_id = "base_footprint";
  vision_msgs::msg::Detection3D det;
  vision_msgs::msg::ObjectHypothesisWithPose hyp;
  hyp.hypothesis.class_id = "object";
  hyp.hypothesis.score = 0.8;
  det.results.push_back(hyp);
  det.bbox.center.position.x = 0.16;
  msg.detections.push_back(det);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  exec.add_node(talker);
  // 0.1 s마다 내고 돌리며 계산한다(받는 쪽 끊김 0.5 s 안)
  bool failed = false;
  for (int i = 0; i < 10 && !failed; ++i) {
    pub->publish(msg);
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (std::chrono::steady_clock::now() < end) {
      exec.spin_some(std::chrono::milliseconds(10));
    }
    stop.feed(scanWithDisc(0.20, 0.0, 0.04));
    try {
      step();
    } catch (const nav2_core::PatienceExceeded &) {
      failed = true;
    }
  }
  EXPECT_TRUE(failed);
  EXPECT_NE(stop.diag().find("\"vision\":\"object_in_band\""), std::string::npos) << stop.diag();
}

TEST_F(PeopleStopVisionTest, AnObjectBesideThePathDoesNotStartAWait)
{
  // 띠 밖 물체: 기다림도 실패도 없다(게이트는 기다림을 만들지 않는다)
  stop.see({{"object", 0.9, 0.16, 0.20}});
  for (int i = 0; i < 5; ++i) {
    stop.feed(scanWithDisc(0.20, 0.24, 0.04));
    EXPECT_NO_THROW(step());
    sleepS(0.1);
  }
  EXPECT_FALSE(stop.waiting());
}

// 12-07 Codex 1회차: 끄면 새 값 검사도 하지 않는다, 켜면 base_frame은 base_footprint여야 한다,
// 예외 뒤에는 지켜보기(idleTick)가 기다림 · 상한 표지를 이어 가고 물체가 치워지면 함께 푼다
TEST(PeopleStopVisionConfig, OffIgnoresTheVisionValuesAndOnNeedsBaseFootprint)
{
  rclcpp::init(0, nullptr);
  auto make = [](bool on, const std::string & base, double stale) {
      auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("vision_config_test");
      const std::string pre = std::string(kName) + ".people.";
      node->declare_parameter(pre + "inner_controller", std::string("fake::Fake"));
      node->declare_parameter(pre + "peers_topic", std::string(""));
      node->declare_parameter(pre + "vision_kind_gate", on);
      node->declare_parameter(pre + "vision_stale_s", stale);
      node->declare_parameter(pre + "base_frame", base);
      auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
      Testable stop;
      stop.configure(node, kName, tf, nullptr);
    };
  EXPECT_NO_THROW(make(false, "base_footprint", 0.0));
  EXPECT_NO_THROW(make(false, "base_link", 0.5));
  EXPECT_THROW(make(true, "base_footprint", 0.0), std::runtime_error);
  EXPECT_THROW(make(true, "base_link", 0.5), std::runtime_error);
  EXPECT_NO_THROW(make(true, "base_footprint", 0.5));
  // 끄면 비전 값의 타입이 틀린 override도 막지 않는다(선언하지 않는다)
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({{std::string(kName) + ".people.inner_controller", "fake::Fake"},
      {std::string(kName) + ".people.peers_topic", ""},
      {std::string(kName) + ".people.vision_stale_s", "half a second"}});
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("vision_type_test", opts);
    auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    Testable stop;
    EXPECT_NO_THROW(stop.configure(node, kName, tf, nullptr));
  }
  rclcpp::shutdown();
}

TEST_F(PeopleStopVisionTest, AfterTheVisionBlockTheWatchKeepsTheWaitAndMarkerUntilTheObjectIsGone)
{
  stop.see(kindAhead("object"));
  ASSERT_EQ(failAfter(1.0), 2);
  EXPECT_EQ(latchedCap(node), std::optional<bool>(true));
  // 계산이 멈춘 뒤(reset · cancel 없이) 신호 타이머가 기다림과 표지를 이어 간다
  sleepS(0.3);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_EQ(stop.idle(), std::optional<bool>(true));
  EXPECT_TRUE(stop.capped());
  std::optional<bool> v;
  for (int i = 0; i < 15 && v != std::optional<bool>(false); ++i) {
    stop.feed(scanWithDisc(5.0, 5.0, 0.04));
    v = stop.idle();
    sleepS(0.1);
  }
  ASSERT_EQ(v, std::optional<bool>(false));
  EXPECT_FALSE(stop.capped());
  EXPECT_EQ(latchedCap(node), std::optional<bool>(false));
}

TEST_F(PeopleStopVisionTest, TheBlockingComputationsSendNoCommand)
{
  // 막기 전 계산(scan 하나, 거르개 k = 2 전)은 보통대로, 막는 계산부터는 예외(controller_server가 0을 낸다)
  stop.see(kindAhead("object"));
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_NO_THROW(step());
  sleepS(0.1);
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_THROW(step(), nav2_core::PatienceExceeded);
  // 다시 온 계산도 예외: 바퀴 명령이 나가지 않는다
  stop.feed(scanWithDisc(0.20, 0.0, 0.04));
  EXPECT_THROW(step(), nav2_core::PatienceExceeded);
}
