// ClosingGuardShim · GuardProgressChecker 시험: 가짜 안쪽 controller를 넣고 2D 장면(벽 · 사람)을 흉내 낸다.
// 로봇 자세는 낸 명령대로 바로 움직인다(미끄럼 없음). 라이다는 실물처럼 base 뒤 1.7 cm에 거꾸로 달렸다
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "pode_closing_guard/closing_guard_shim.hpp"
#include "pode_closing_guard/dodge.hpp"
#include "pode_closing_guard/guard_board.hpp"
#include "pode_closing_guard/guard_progress_checker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"

using pode_closing_guard::ClosingGuardShim;
using pode_closing_guard::DodgeKind;
using Phase = pode_closing_guard::ClosingGuardShim::Phase;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.05;
const std::vector<pode_closing_guard::Pt> kBody{
  {0.040, 0.056}, {0.040, -0.056}, {-0.076, -0.056}, {-0.076, 0.056}};

class FakeInner : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, std::string,
    std::shared_ptr<tf2_ros::Buffer>, std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}
  void setPlan(const nav_msgs::msg::Path &) override {++plans;}
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped &, const geometry_msgs::msg::Twist &,
    nav2_core::GoalChecker *) override
  {
    ++calls;
    geometry_msgs::msg::TwistStamped t;
    t.twist.linear.x = v;
    t.twist.angular.z = w;
    return t;
  }
  bool cancel() override {++cancels; return true;}
  void setSpeedLimit(const double &, const bool &) override {}
  double v{0.12};
  double w{0.0};
  int calls{0};
  int plans{0};
  int cancels{0};
};

class TestShim : public ClosingGuardShim
{
public:
  std::shared_ptr<FakeInner> fake = std::make_shared<FakeInner>();

  // 스캔 한 장(레이 하나)을 그때 라이다 자리와 함께 넣고, 지금 자세에서 본 점을 돌려준다
  std::vector<pode_closing_guard::Pt> pointsFor(
    int ray, float range, double lx, double ly, double yaw, const pode_closing_guard::Pose2 & here,
    bool plan)
  {
    exec_rays_.assign(pode_closing_guard::kRays, static_cast<float>(pode_closing_guard::kRayFar));
    exec_rays_[ray] = range;
    have_exec_ = true;
    scan_lx_ = lx;
    scan_ly_ = ly;
    scan_yaw_ = yaw;
    return plan ? planPoints(here) : execPoints(here);
  }

  // 다가오는 앞 레이로 판정을 걸리게 한 뒤, 가장 새 스캔을 latest로 두고 위협점을 돌려준다(걸린 레이 번호는 그대로)
  std::vector<pode_closing_guard::Pt> threatsAfter(const std::vector<float> & latest, size_t * caught = nullptr)
  {
    for (int i = 0; i < 40; ++i) {
      std::vector<float> rays(pode_closing_guard::kRays, 1.0f);
      std::fill(rays.begin() + 172, rays.begin() + 189, static_cast<float>(0.60 - 0.01 * i));
      guard_.add_scan(rays, 0.0, 0.0, 0.0, 200.0 + 0.05 * i, 200.0 + 0.05 * i);
    }
    if (caught) {
      *caught = guard_.caught().size();
    }
    exec_rays_ = latest;
    have_exec_ = true;
    scan_lx_ = 0.0;
    scan_ly_ = 0.0;
    scan_yaw_ = 0.0;
    return threatPoints({0.0, 0.0, 0.0});
  }

  // threatsAfter와 같이 판정을 걸리게 하고 가장 새 스캔을 latest로 둔 채, 오래 서 있던 막기에서 비키기를 한 번 재 본다
  bool dodgesWith(const std::vector<float> & latest)
  {
    threatsAfter(latest);
    const rclcpp::Time now = clock_->now();
    exec_stamp_ = now;
    phase_ = Phase::kStop;
    stand_since_ = now - rclcpp::Duration::from_seconds(5.0);
    last_plan_try_ = rclcpp::Time(0, 0, now.get_clock_type());
    dodges_ = 0;
    total_m_ = 0.0;
    maybeDodge(now, {0.0, 0.0, 0.0}, 0.0);
    return phase_ == Phase::kDodge;
  }

protected:
  nav2_core::Controller::Ptr createInner(const std::string &) override {return fake;}
};

class FakeChecker : public nav2_core::ProgressChecker
{
public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &) override {}
  bool check(geometry_msgs::msg::PoseStamped &) override {++checks; return answer;}
  void reset() override {++resets;}
  bool answer{false};
  int checks{0};
  int resets{0};
};

class TestChecker : public pode_closing_guard::GuardProgressChecker
{
public:
  std::shared_ptr<FakeChecker> fake = std::make_shared<FakeChecker>();

protected:
  nav2_core::ProgressChecker::Ptr createInner(const std::string &) override {return fake;}
};

struct Pose {double x, y, yaw;};

Pose mul(const Pose & a, const Pose & b)
{
  return {a.x + std::cos(a.yaw) * b.x - std::sin(a.yaw) * b.y,
    a.y + std::sin(a.yaw) * b.x + std::cos(a.yaw) * b.y, std::remainder(a.yaw + b.yaw, 2.0 * kPi)};
}

struct Seg {double x0, y0, x1, y1;};
struct Circle {double x, y, r;};

// 장면: 벽은 그대로, 사람은 시각과 로봇 자세에 따라 움직인다
struct Scene
{
  std::vector<Seg> walls;
  std::function<std::vector<Circle>(double t, const Pose & robot)> people;
};

struct Trace
{
  int steps{0};
  double min_person_gap{9.0};
  double min_x{9.0};
  std::vector<double> v_out;
  std::vector<double> w_out;
  std::vector<Phase> phase;
};

class ShimTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    static int serial = 0;
    tag_ = std::to_string(serial++);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("cg_test" + tag_);
    clock_ = node_->get_clock();
    ASSERT_EQ(rcl_enable_ros_time_override(clock_->get_clock_handle()), RCL_RET_OK);
    setTime();
    tf_ = std::make_shared<tf2_ros::Buffer>(clock_);
    tf_->setUsingDedicatedThread(true);
    costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("cg_costmap" + tag_);
    costmap_->set_parameter(rclcpp::Parameter("global_frame", std::string("odom")));
    costmap_->set_parameter(rclcpp::Parameter("robot_base_frame", std::string("base")));
    costmap_->set_parameter(rclcpp::Parameter("width", 4));
    costmap_->set_parameter(rclcpp::Parameter("height", 4));
    costmap_->set_parameter(rclcpp::Parameter("origin_x", -2.0));
    costmap_->set_parameter(rclcpp::Parameter("origin_y", -2.0));
    costmap_->set_parameter(rclcpp::Parameter("footprint_padding", 0.0));
    costmap_->set_parameter(rclcpp::Parameter(
        "footprint", std::string("[[0.04, 0.056], [0.04, -0.056], [-0.076, -0.056], [-0.076, 0.056]]")));
    costmap_->on_configure(rclcpp_lifecycle::State());
  }

  void setTime()
  {
    (void)!rcl_set_ros_time_override(clock_->get_clock_handle(), static_cast<int64_t>(t_ * 1e9));
  }

  void tfSet(const std::string & a, const std::string & b, const Pose & p, double t, bool st)
  {
    geometry_msgs::msg::TransformStamped m;
    m.header.frame_id = a;
    m.child_frame_id = b;
    m.header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9), RCL_ROS_TIME);
    m.transform.translation.x = p.x;
    m.transform.translation.y = p.y;
    m.transform.rotation.z = std::sin(0.5 * p.yaw);
    m.transform.rotation.w = std::cos(0.5 * p.yaw);
    tf_->setTransform(m, "test", st);
  }

  sensor_msgs::msg::LaserScan::SharedPtr scan(const Pose & robot, const Scene & sc, double t)
  {
    auto s = std::make_shared<sensor_msgs::msg::LaserScan>();
    s->header.frame_id = "laser";
    s->header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9), RCL_ROS_TIME);
    s->angle_min = -kPi;
    s->angle_increment = 2.0 * kPi / 720.0;
    s->scan_time = 0.1;
    s->range_min = 0.02;
    s->range_max = 12.0;
    const Pose l = mul(robot, {-0.017, 0.0, kPi});
    const auto people = sc.people ? sc.people(t, robot) : std::vector<Circle>{};
    std::normal_distribution<double> noise(0.0, 0.003);
    for (int i = 0; i < 720; ++i) {
      const double a = l.yaw + s->angle_min + i * s->angle_increment;
      const double dx = std::cos(a), dy = std::sin(a);
      double best = INFINITY;
      for (const auto & g : sc.walls) {
        const double ex = g.x1 - g.x0, ey = g.y1 - g.y0, den = dx * ey - dy * ex;
        if (std::abs(den) < 1e-12) {
          continue;
        }
        const double r = ((g.x0 - l.x) * ey - (g.y0 - l.y) * ex) / den;
        const double u = ((g.x0 - l.x) * dy - (g.y0 - l.y) * dx) / den;
        if (r > 0.0 && u >= 0.0 && u <= 1.0) {
          best = std::min(best, r);
        }
      }
      for (const auto & c : people) {
        const double fx = l.x - c.x, fy = l.y - c.y;
        const double b = fx * dx + fy * dy;
        const double q = fx * fx + fy * fy - c.r * c.r;
        const double disc = b * b - q;
        if (disc >= 0.0) {
          const double r = -b - std::sqrt(disc);
          if (r > 0.0) {
            best = std::min(best, r);
          }
        }
      }
      s->ranges.push_back(std::isfinite(best) ? static_cast<float>(best + noise(rng_)) : INFINITY);
    }
    return s;
  }

  std::shared_ptr<TestShim> make(
    const std::string & mode, double after_s = 1.0, bool use_costmap = false,
    const std::vector<rclcpp::Parameter> & extra = {})
  {
    const std::string n = "FollowPath.";
    node_->declare_parameter(n + "closing_guard_inner_controller", std::string("fake::Inner"));
    node_->declare_parameter(n + "closing_guard_mode", mode);
    node_->declare_parameter(n + "closing_dodge_use_costmap", use_costmap);
    node_->declare_parameter(n + "closing_dodge_after_s", after_s);
    for (const auto & e : extra) {
      node_->declare_parameter(n + e.get_name(), e.get_parameter_value());
    }
    auto s = std::make_shared<TestShim>();
    tfSet("base", "laser", {-0.017, 0.0, kPi}, t_, true);
    tfSet("odom", "base", robot_, t_, false);
    s->configure(node_, "FollowPath", tf_, costmap_);
    s->activate();
    return s;
  }

  // n 주기 돌린다. stop_when이 참이면 일찍 멈춘다
  Trace drive(
    TestShim & shim, const Scene & sc, int n,
    const std::function<bool(const Trace &)> & stop_when = {})
  {
    Trace out;
    for (int i = 0; i < n; ++i) {
      t_ += kDt;
      setTime();
      robot_ = mul(robot_, {v_ * kDt, 0.0, w_ * kDt});
      if (feed_tf_) {
        tfSet("odom", "base", robot_, t_, false);
      }
      if (i % 2 == 0 && feed_scans_) {
        shim.onScan(scan(robot_, sc, t_));
      }
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "odom";
      pose.pose.position.x = robot_.x;
      pose.pose.position.y = robot_.y;
      pose.pose.orientation.z = std::sin(0.5 * robot_.yaw);
      pose.pose.orientation.w = std::cos(0.5 * robot_.yaw);
      geometry_msgs::msg::Twist vel;
      vel.linear.x = v_;
      vel.angular.z = w_;
      const auto cmd = shim.computeVelocityCommands(pose, vel, nullptr);
      v_ = cmd.twist.linear.x;
      w_ = cmd.twist.angular.z;
      out.v_out.push_back(v_);
      out.w_out.push_back(w_);
      out.phase.push_back(shim.phase());
      out.min_x = std::min(out.min_x, robot_.x);
      if (sc.people) {
        for (const auto & c : sc.people(t_, robot_)) {
          // 몸 다각형과 원 사이
          const double cx = c.x - robot_.x, cy = c.y - robot_.y;
          const double bx = std::cos(-robot_.yaw) * cx - std::sin(-robot_.yaw) * cy;
          const double by = std::sin(-robot_.yaw) * cx + std::cos(-robot_.yaw) * cy;
          out.min_person_gap = std::min(
            out.min_person_gap, pode_closing_guard::polygon_distance(kBody, {bx, by}) - c.r);
        }
      }
      ++out.steps;
      if (stop_when && stop_when(out)) {
        break;
      }
    }
    return out;
  }

  std::string tag_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::mt19937 rng_{7};
  double t_{100.0};
  Pose robot_{0.0, 0.0, 0.0};
  double v_{0.0}, w_{0.0};
  bool feed_scans_{true};
  bool feed_tf_{true};
};

// 폭 0.35 m 통로(y = +-0.175), x -1.5 ~ 2.5
std::vector<Seg> corridorWalls()
{
  return {{-1.5, 0.175, 2.5, 0.175}, {-1.5, -0.175, 2.5, -0.175}};
}

// 앞에서 0.10 m/s로 걸어오는 사람. 로봇 중심과 stand_gap까지 오면 그 자리에 선다(한 번 서면 계속)
std::function<std::vector<Circle>(double, const Pose &)> walker(
  double x0, double t0, double speed, double stand_gap)
{
  auto stood = std::make_shared<double>(NAN);
  auto last_x = std::make_shared<double>(x0);
  auto last_t = std::make_shared<double>(NAN);
  return [=](double t, const Pose & robot) {
           if (std::isnan(*last_t)) {
             *last_t = t;
           }
           if (std::isnan(*stood) && t > *last_t) {
             const double moving = t >= t0 ? speed * (t - *last_t) : 0.0;
             *last_x -= moving;
             if (*last_x - robot.x <= stand_gap) {
               *stood = *last_x;
             }
           }
           *last_t = std::max(*last_t, t);
           return std::vector<Circle>{{std::isnan(*stood) ? *last_x : *stood, 0.0, 0.04}};
         };
}
// 다른 장면에 사람(원) 하나를 더한다
std::function<std::vector<Circle>(double, const Pose &)> plus(
  std::function<std::vector<Circle>(double, const Pose &)> a,
  std::function<std::vector<Circle>(double, const Pose &)> b)
{
  return [=](double t, const Pose & robot) {
           auto out = a(t, robot);
           const auto more = b(t, robot);
           out.insert(out.end(), more.begin(), more.end());
           return out;
         };
}

double dodgeSpeedMax(const Trace & r)
{
  double m = 0.0;
  for (size_t i = 0; i < r.v_out.size(); ++i) {
    if (r.phase[i] == Phase::kDodge) {
      m = std::max(m, std::abs(r.v_out[i]));
    }
  }
  return m;
}
}  // namespace

// 막기가 한 번도 걸리지 않은 goal도 상태 글 하나(idle)는 남아, 판정이 "감싸개가 돌았다"를 볼 수 있다
TEST_F(ShimTest, PublishesIdleOnceOnTheFirstCycleSoAQuietRunIsStillSeen)
{
  const std::string topic = "cg_state_" + tag_;
  auto listener = std::make_shared<rclcpp::Node>("cg_listen" + tag_);
  auto got = std::make_shared<std::vector<std::string>>();
  auto sub = listener->create_subscription<std_msgs::msg::String>(
    topic, rclcpp::QoS(10), [got](const std_msgs::msg::String & m) {got->push_back(m.data);});
  auto shim = make("stop", 1.0, false, {rclcpp::Parameter("closing_state_topic", topic)});
  for (int i = 0; i < 250 && node_->count_subscribers(topic) == 0; ++i) {
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_GE(node_->count_subscribers(topic), 1u);
  const Scene sc{{}, {}};  // 빈 바닥: 막기는 한 번도 걸리지 않는다
  drive(*shim, sc, 40);
  EXPECT_EQ(shim->stops(), 0);
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(listener);
  for (int i = 0; i < 100 && got->empty(); ++i) {
    ex.spin_some(std::chrono::milliseconds(20));
  }
  ex.spin_some(std::chrono::milliseconds(200));
  EXPECT_EQ(*got, std::vector<std::string>{"idle"});
  // goal이 끝나면 controller_server가 모든 controller의 reset()을 부른다(publishZeroVelocity). 계산 주기를 돌지 않은
  // 감싸개(그 goal에 안 쓰인 칸)는 reset만으로 글을 내지 않는다
  shim->reset();
  shim->reset();
  ex.spin_some(std::chrono::milliseconds(200));
  EXPECT_EQ(got->size(), 1u);
  // 다음 goal도 조용하면 첫 주기에 idle 하나
  drive(*shim, sc, 20);
  for (int i = 0; i < 100 && got->size() < 2; ++i) {
    ex.spin_some(std::chrono::milliseconds(20));
  }
  ex.spin_some(std::chrono::milliseconds(200));
  EXPECT_EQ(*got, (std::vector<std::string>{"idle", "idle"}));
}

TEST_F(ShimTest, StopModeIgnoresAWallTheRobotDrivesUpTo)
{
  auto shim = make("stop");
  const Scene sc{{{0.85, -1.0, 0.85, 1.0}}, {}};  // 앞 벽: 끝에서 라이다까지 약 0.12 m
  const auto r = drive(*shim, sc, 100);  // 5 s, 0.6 m
  EXPECT_EQ(shim->stops(), 0);
  EXPECT_EQ(std::count(r.phase.begin(), r.phase.end(), Phase::kIdle), r.steps);
  EXPECT_NEAR(r.v_out.back(), 0.12, 1e-12);
}

TEST_F(ShimTest, StopModeBlocksOnlyForwardForAPersonAndGoesOnWhenItStands)
{
  auto shim = make("stop");
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.15, 0.20)};
  auto r = drive(*shim, sc, 200, [&](const Trace & run) {return run.phase.back() == Phase::kStop;});
  ASSERT_EQ(r.phase.back(), Phase::kStop);
  EXPECT_EQ(shim->stops(), 1);
  // 막는 동안: 전진만 0, 회전과 후진은 그대로
  shim->fake->w = 0.5;
  r = drive(*shim, sc, 1);
  EXPECT_DOUBLE_EQ(r.v_out.back(), 0.0);
  EXPECT_DOUBLE_EQ(r.w_out.back(), 0.5);
  shim->fake->w = 0.0;
  shim->fake->v = -0.05;
  r = drive(*shim, sc, 1);
  EXPECT_DOUBLE_EQ(r.v_out.back(), -0.05);
  shim->fake->v = 0.12;
  // 사람이 서면(다가오지 않으면) 다시 간다. stop은 비키지 않는다
  r = drive(*shim, sc, 200, [&](const Trace & run) {return run.phase.back() == Phase::kIdle;});
  EXPECT_EQ(r.phase.back(), Phase::kIdle);
  EXPECT_NEAR(r.v_out.back(), 0.12, 1e-12);
  EXPECT_EQ(shim->dodges(), 0);
  EXPECT_GT(r.min_person_gap, 0.0);
}

TEST_F(ShimTest, DodgeModeBacksOutOfACorridorAndHandsBackToTheInnerController)
{
  auto shim = make("dodge");
  // 사람은 로봇 중심 0.16 m까지 계속 온다(몸 사이 8 cm)
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  const auto r = drive(*shim, sc, 600, [&](const Trace & run) {
        return shim->dodges() > 0 && run.phase.back() == Phase::kIdle;
      });
  ASSERT_GE(shim->dodges(), 1);
  ASSERT_TRUE(shim->lastKind().has_value());
  EXPECT_EQ(*shim->lastKind(), DodgeKind::kBack);
  EXPECT_EQ(r.phase.back(), Phase::kIdle);
  // 비키는 동안 뒤로만 갔고(회전 없음), 사람과 닿지 않았다
  bool backed = false;
  for (size_t i = 0; i < r.v_out.size(); ++i) {
    if (r.phase[i] == Phase::kDodge) {
      backed = backed || r.v_out[i] < 0.0;
      EXPECT_LE(r.v_out[i], 0.0) << i;
    }
  }
  EXPECT_TRUE(backed);
  EXPECT_GT(r.min_person_gap, 0.0);
  // 길이 비면 안쪽 controller 명령(전진)으로 돌아간다
  EXPECT_NEAR(r.v_out.back(), 0.12, 1e-12);
}

TEST_F(ShimTest, DodgeModeStandsWhenThereIsNoRoom)
{
  auto shim = make("dodge");
  // 뒤 벽: 몸 뒤 4 cm. 사람은 로봇 중심 0.16 m까지 온다
  Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  sc.walls.push_back({-0.116, -0.175, -0.116, 0.175});
  // 로봇이 앞으로 가면 뒤 벽에서 멀어지므로 안쪽 명령은 0(제자리)으로 둔다
  shim->fake->v = 0.0;
  const auto r = drive(*shim, sc, 400, [&](const Trace &) {return shim->noRooms() > 0;});
  EXPECT_GE(shim->noRooms(), 1);
  EXPECT_EQ(shim->dodges(), 0);
  for (const double v : r.v_out) {
    EXPECT_LE(std::abs(v), 1e-12);
  }
  EXPECT_NE(r.phase.back(), Phase::kIdle);
}

TEST_F(ShimTest, CancelEndsTheEpisode)
{
  auto shim = make("stop");
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.15, 0.20)};
  drive(*shim, sc, 200, [&](const Trace & run) {return run.phase.back() == Phase::kStop;});
  ASSERT_EQ(shim->phase(), Phase::kStop);
  EXPECT_TRUE(shim->cancel());
  EXPECT_EQ(shim->phase(), Phase::kIdle);
  EXPECT_EQ(shim->fake->cancels, 1);
}

TEST_F(ShimTest, BadModeStopsConfigure)
{
  node_->declare_parameter("FollowPath.closing_guard_inner_controller", std::string("fake::Inner"));
  node_->declare_parameter("FollowPath.closing_guard_mode", std::string("wave"));
  TestShim s;
  EXPECT_THROW(s.configure(node_, "FollowPath", tf_, costmap_), std::runtime_error);
}

TEST_F(ShimTest, ProgressCheckerExcusesOnlyWhileTheGuardActsAndUpToTheCap)
{
  node_->declare_parameter(
    "progress_checker.closing_guard_inner_progress_checker", std::string("fake::Checker"));
  node_->declare_parameter("progress_checker.closing_guard_excuse_s", 5.0);
  TestChecker c;
  c.initialize(node_, "progress_checker");
  auto & board = pode_closing_guard::GuardBoard::instance();
  const std::string key = node_->get_fully_qualified_name();
  geometry_msgs::msg::PoseStamped pose;
  const auto at = [&](double t) {
      t_ = t;
      setTime();
      return static_cast<int64_t>(t * 1e9);
    };
  // 막기가 없으면 안쪽 검사 그대로
  EXPECT_FALSE(c.check(pose));
  EXPECT_EQ(c.fake->checks, 1);
  // 막는 동안: 안쪽을 되돌리고 진행 중으로 답한다
  board.mark(key, true, at(200.0));
  EXPECT_TRUE(c.check(pose));
  EXPECT_EQ(c.fake->checks, 1);
  EXPECT_GE(c.fake->resets, 1);
  // 끝난 뒤 1 s(grace)까지 봐주고, 그 뒤는 안쪽 검사(shim은 막는 동안 주기마다 적는다)
  board.mark(key, true, at(201.0));
  board.mark(key, false, at(201.05));
  at(201.5);
  EXPECT_TRUE(c.check(pose));
  at(202.5);
  EXPECT_FALSE(c.check(pose));
  EXPECT_EQ(c.fake->checks, 2);
  // 이어진 막기가 상한(5 s)을 넘으면 더 봐주지 않는다
  for (double t = 210.0; t <= 216.0; t += 0.5) {
    board.mark(key, true, at(t));
  }
  EXPECT_FALSE(c.check(pose));
  EXPECT_EQ(c.cappedCount(), 1);
  board.clear(key);
}

// 막는 중으로 적힌 뒤 shim이 더 불리지 않으면(감싸지 않은 후진 controller로 바뀜 등) 끝없이 봐주지 않는다
TEST_F(ShimTest, ProgressCheckerDoesNotExcuseAStaleActiveMark)
{
  node_->declare_parameter(
    "progress_checker.closing_guard_inner_progress_checker", std::string("fake::Checker"));
  TestChecker c;
  c.initialize(node_, "progress_checker");
  auto & board = pode_closing_guard::GuardBoard::instance();
  const std::string key = node_->get_fully_qualified_name();
  geometry_msgs::msg::PoseStamped pose;
  const auto at = [&](double t) {
      t_ = t;
      setTime();
      return static_cast<int64_t>(t * 1e9);
    };
  board.mark(key, true, at(300.0));
  at(300.2);
  EXPECT_TRUE(c.check(pose));
  at(302.0);
  EXPECT_FALSE(c.check(pose));
  at(330.0);
  EXPECT_FALSE(c.check(pose));
  EXPECT_EQ(c.fake->checks, 2);
  board.clear(key);
}

// 비키는 중 몸 뒤 2 cm 안으로 새 물체가 들어오면 자기 몸 점으로 지우지 않고 멈춘다
TEST_F(ShimTest, DodgeStopsForSomethingThatStepsInBehindWithinTheSelfMargin)
{
  auto shim = make("dodge");
  auto placed = std::make_shared<bool>(false);
  auto at = std::make_shared<std::vector<Circle>>();
  TestShim * raw = shim.get();
  // 몸 뒤 끝에서 1.6 cm 뒤에 몸 폭만 한 납작한 판(작은 원을 한 줄로): 모든 점이 자기 몸 여유 2 cm 안이다
  auto intruder = [raw, placed, at](double, const Pose & robot) {
      if (!*placed && raw->phase() == Phase::kDodge) {
        *placed = true;
        for (double y = -0.05; y <= 0.05 + 1e-9; y += 0.004) {
          at->push_back(Circle{robot.x - 0.076 - 0.016 - 0.002, robot.y + y, 0.002});
        }
      }
      return *at;
    };
  const Scene sc{corridorWalls(), plus(walker(1.6, 101.0, 0.10, 0.16), intruder)};
  const auto r = drive(*shim, sc, 400, [&](const Trace &) {return *placed && shim->aborts() > 0;});
  ASSERT_TRUE(*placed);
  EXPECT_GE(shim->aborts(), 1);
  EXPECT_GT(r.min_person_gap, 0.0);
}

// 비키는 중 라이다가 끊기면 낡은 점으로 계속 가지 않는다
TEST_F(ShimTest, DodgeStopsWhenTheScanGoesStale)
{
  auto shim = make("dodge");
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  drive(*shim, sc, 600, [&](const Trace & run) {return run.phase.back() == Phase::kDodge;});
  ASSERT_EQ(shim->phase(), Phase::kDodge);
  feed_scans_ = false;
  const double x0 = robot_.x;
  const auto r = drive(*shim, sc, 40);
  EXPECT_GE(shim->aborts(), 1);
  EXPECT_NE(r.phase.back(), Phase::kDodge);
  // 0.3 s(나이 상한) + 한 주기 안에서 멈춘다: 0.08 m/s로 3 cm 남짓
  EXPECT_LT(x0 - robot_.x, 0.035);
}

// 이번 일에 남은 거리보다 긴 비키기는 시작하지 않는다
TEST_F(ShimTest, DodgeDoesNotStartAMoveLongerThanTheDistanceLeft)
{
  auto shim = make("dodge", 1.0, false, {rclcpp::Parameter("closing_dodge_max_total_m", 0.1)});
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  shim->fake->v = 0.0;
  const double x0 = robot_.x;
  drive(*shim, sc, 400, [&](const Trace &) {return shim->noRooms() > 0;});
  EXPECT_GE(shim->noRooms(), 1);
  EXPECT_EQ(shim->dodges(), 0);
  EXPECT_NEAR(robot_.x, x0, 1e-9);
}

// Nav2 속도 제한은 비키는 속도에도 걸린다(절대값 · 비율)
TEST_F(ShimTest, DodgeHonoursTheSpeedLimit)
{
  auto shim = make("dodge");
  shim->setSpeedLimit(0.04, false);
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  const auto r = drive(*shim, sc, 600, [&](const Trace & run) {
        return shim->dodges() > 0 && run.phase.back() == Phase::kIdle;
      });
  ASSERT_GE(shim->dodges(), 1);
  EXPECT_LE(dodgeSpeedMax(r), 0.04 + 1e-9);
  EXPECT_GT(dodgeSpeedMax(r), 0.0);
}

TEST_F(ShimTest, DodgeHonoursAPercentSpeedLimit)
{
  auto shim = make("dodge");
  shim->setSpeedLimit(50.0, true);
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  const auto r = drive(*shim, sc, 600, [&](const Trace & run) {
        return shim->dodges() > 0 && run.phase.back() == Phase::kIdle;
      });
  ASSERT_GE(shim->dodges(), 1);
  EXPECT_LE(dodgeSpeedMax(r), 0.04 + 1e-9);
}

// local costmap이 뒤를 막으면(라이다에 안 보이는 것) 통로에서는 비키지 않고 선다
TEST_F(ShimTest, DodgeChecksTheLocalCostmap)
{
  auto * cm = costmap_->getCostmap();
  unsigned int mx = 0, my = 0;
  for (double x = -0.30; x <= -0.08; x += 0.01) {
    for (double y = -0.15; y <= 0.15; y += 0.01) {
      ASSERT_TRUE(cm->worldToMap(x, y, mx, my));
      cm->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  auto shim = make("dodge", 1.0, true);
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  shim->fake->v = 0.0;
  drive(*shim, sc, 400, [&](const Trace &) {return shim->noRooms() > 0;});
  EXPECT_GE(shim->noRooms(), 1);
  EXPECT_EQ(shim->dodges(), 0);
}

// 짧게 풀렸다 다시 걸리기를 되풀이해도 상한은 처음부터 잰다
TEST_F(ShimTest, ProgressCheckerCapSurvivesShortReleases)
{
  node_->declare_parameter(
    "progress_checker.closing_guard_inner_progress_checker", std::string("fake::Checker"));
  node_->declare_parameter("progress_checker.closing_guard_excuse_s", 5.0);
  TestChecker c;
  c.initialize(node_, "progress_checker");
  auto & board = pode_closing_guard::GuardBoard::instance();
  const std::string key = node_->get_fully_qualified_name();
  geometry_msgs::msg::PoseStamped pose;
  const auto at = [&](double t) {
      t_ = t;
      setTime();
      return static_cast<int64_t>(t * 1e9);
    };
  bool last = true;
  for (double t = 500.0; t <= 508.0; t += 0.1) {
    // 0.6 s 걸림, 0.4 s 풀림을 되풀이한다
    const bool active = std::fmod(t - 500.0 + 1e-9, 1.0) < 0.6;
    board.mark(key, active, at(t));
    last = c.check(pose);
  }
  EXPECT_FALSE(last);
  EXPECT_GE(c.cappedCount(), 1);
  board.clear(key);
}

// 점은 스캔 뒤 움직인 만큼 옮긴다(계획 · 실행 모두). 라이다는 base 뒤 1.7 cm, 레이 180 = 정면
TEST_F(ShimTest, PointsAreMovedByTheMotionSinceTheScan)
{
  auto shim = make("dodge");
  const auto a = shim->pointsFor(180, 0.5f, -0.017, 0.0, 0.0, {0.1, 0.0, 0.0}, false);
  ASSERT_EQ(a.size(), 1u);
  EXPECT_NEAR(a[0].x, 0.383, 1e-6);
  EXPECT_NEAR(a[0].y, 0.0, 1e-6);
  const auto b = shim->pointsFor(180, 0.5f, -0.017, 0.0, 0.0, {0.0, 0.0, 0.5 * kPi}, true);
  ASSERT_EQ(b.size(), 1u);
  EXPECT_NEAR(b[0].x, 0.0, 1e-6);
  EXPECT_NEAR(b[0].y, -0.483, 1e-6);
}

// 스캔 시각의 자세를 못 찾으면(odom TF가 멈춤) 그 스캔으로 비키지 않고, 앞 스캔이 낡으면 멈춘다
TEST_F(ShimTest, DodgeStopsWhenTheScanPoseIsMissing)
{
  auto shim = make("dodge");
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  drive(*shim, sc, 600, [&](const Trace & run) {return run.phase.back() == Phase::kDodge;});
  ASSERT_EQ(shim->phase(), Phase::kDodge);
  feed_tf_ = false;
  const double x0 = robot_.x;
  const auto r = drive(*shim, sc, 40);
  EXPECT_GE(shim->aborts(), 1);
  EXPECT_NE(r.phase.back(), Phase::kDodge);
  EXPECT_LT(x0 - robot_.x, 0.035);
}

// 낡은 스캔으로는 비키기를 계획하지 않는다(유지 시간이 길어 아직 걸린 채여도)
TEST_F(ShimTest, DodgeDoesNotPlanOnAStaleScan)
{
  auto shim = make("dodge", 0.5, false, {rclcpp::Parameter("closing_hold_s", 3.0)});
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  shim->fake->v = 0.0;
  drive(*shim, sc, 600, [&](const Trace & run) {return run.phase.back() == Phase::kStop;});
  ASSERT_EQ(shim->phase(), Phase::kStop);
  feed_scans_ = false;
  drive(*shim, sc, 40);  // 2 s: 선 지 0.5 s가 넘었지만 스캔이 0.3 s보다 낡았다
  EXPECT_EQ(shim->dodges(), 0);
  EXPECT_EQ(shim->phase(), Phase::kStop);
  feed_scans_ = true;
  drive(*shim, sc, 60, [&](const Trace &) {return shim->dodges() > 0;});
  EXPECT_EQ(shim->dodges(), 1);
}

// 비키는 도중 속도 제한이 낮아지면 바로 따른다
TEST_F(ShimTest, DodgeFollowsASpeedLimitChangedMidway)
{
  auto shim = make("dodge");
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  drive(*shim, sc, 600, [&](const Trace & run) {return run.phase.back() == Phase::kDodge;});
  ASSERT_EQ(shim->phase(), Phase::kDodge);
  shim->setSpeedLimit(0.04, false);
  const auto r = drive(*shim, sc, 200, [&](const Trace & run) {return run.phase.back() != Phase::kDodge;});
  EXPECT_LE(dodgeSpeedMax(r), 0.04 + 1e-9);
  EXPECT_GT(dodgeSpeedMax(r), 0.0);
  EXPECT_EQ(shim->aborts(), 0);
}

// 계속 다가와 늘릴 때도 이번 일의 거리 상한을 넘지 않는다(지금 조각에 남은 길이까지 셈)
TEST_F(ShimTest, DodgeExtensionStaysInsideTheDistanceCap)
{
  auto shim = make("dodge", 1.0, false, {rclcpp::Parameter("closing_dodge_max_total_m", 0.18)});
  // 사람이 몸 앞 2 cm까지 계속 온다
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.10)};
  shim->fake->v = 0.0;
  const double x0 = robot_.x;
  const auto r = drive(*shim, sc, 800, [&](const Trace &) {return shim->dodges() > 0 &&
        shim->phase() != Phase::kDodge;});
  ASSERT_GE(shim->dodges(), 1);
  EXPECT_LE(x0 - r.min_x, 0.18 + 0.005);
}

// 마지막 막기에서 10 s 안에 다시 걸리면 같은 막기로 보고 상한을 이어서 잰다(풀림 표시가 언제 왔든).
// 10 s 넘게 끊겼다 다시 걸리면 새로 잰다(그 사이 낡은 막는 중 표시 뒤에 풀림이 와도)
TEST_F(ShimTest, ProgressCheckerJoinsWithinTenSecondsOfTheLastMark)
{
  node_->declare_parameter(
    "progress_checker.closing_guard_inner_progress_checker", std::string("fake::Checker"));
  node_->declare_parameter("progress_checker.closing_guard_excuse_s", 5.0);
  node_->declare_parameter("progress_checker.closing_guard_grace_s", 2.0);
  TestChecker c;
  c.initialize(node_, "progress_checker");
  auto & board = pode_closing_guard::GuardBoard::instance();
  const std::string key = node_->get_fully_qualified_name();
  geometry_msgs::msg::PoseStamped pose;
  const auto at = [&](double t) {
      t_ = t;
      setTime();
      return static_cast<int64_t>(t * 1e9);
    };
  board.mark(key, true, at(600.0));
  board.mark(key, false, at(600.1));
  for (double t = 602.05; t <= 605.6; t += 0.05) {
    board.mark(key, true, at(t));
  }
  EXPECT_FALSE(c.check(pose));
  EXPECT_EQ(c.cappedCount(), 1);
  // 20 s 끊겼다가 다시 걸림: 새 막기
  board.mark(key, true, at(626.0));
  EXPECT_TRUE(c.check(pose));
  // 낡은 막는 중 표시(15 s 끊김) 뒤에 풀림이 오고 1 s 뒤 다시 걸림: 새 막기
  board.mark(key, true, at(700.0));
  board.mark(key, false, at(715.0));
  board.mark(key, true, at(716.0));
  EXPECT_TRUE(c.check(pose));
  // 4 s씩 걸리고 3 s씩 풀리기를 되풀이해도(grace 2 s 밖으로 풀려도) 상한을 이어서 재 결국 봐주지 않는다
  bool last = true;
  for (double t = 800.0; t < 830.0; t += 0.1) {
    board.mark(key, std::fmod(t - 800.0 + 1e-9, 7.0) < 4.0, at(t));
    last = c.check(pose);
  }
  EXPECT_FALSE(last);
  board.clear(key);
}

// 두 막기 사이에 로봇이 이어진 막기를 시작한 자리에서 5 cm 넘게 옮겨 갔으면 새 막기로 보고 상한을 처음부터 잰다.
// 막는 중의 움직임(비키기)이나, 비켰다가 처음 자리로 돌아온 것은 진행으로 치지 않는다
TEST_F(ShimTest, ProgressCheckerStartsANewCapAfterTheRobotReallyMoved)
{
  node_->declare_parameter(
    "progress_checker.closing_guard_inner_progress_checker", std::string("fake::Checker"));
  node_->declare_parameter("progress_checker.closing_guard_excuse_s", 10.0);
  TestChecker c;
  c.initialize(node_, "progress_checker");
  auto & board = pode_closing_guard::GuardBoard::instance();
  const std::string key = node_->get_fully_qualified_name();
  geometry_msgs::msg::PoseStamped pose;
  const auto at = [&](double t) {
      t_ = t;
      setTime();
      return static_cast<int64_t>(t * 1e9);
    };
  // Codex 사례: 8 s 막힘, 8 s 동안 0.5 m 달림, 다시 막힘. 두 번째 막기 4 s(이어 세면 20 s)에도 봐준다
  for (double t = 900.0; t <= 908.0 + 1e-9; t += 0.05) {
    board.mark(key, true, at(t), 0.0, 0.0);
  }
  for (double t = 908.05; t <= 916.0 + 1e-9; t += 0.05) {
    board.mark(key, false, at(t), 0.5 * (t - 908.0) / 8.0, 0.0);
  }
  for (double t = 916.05; t <= 920.0 + 1e-9; t += 0.05) {
    board.mark(key, true, at(t), 0.5, 0.0);
  }
  EXPECT_TRUE(c.check(pose));
  EXPECT_EQ(c.cappedCount(), 0);
  board.clear(key);
  // 막는 중에 뒤로 15 cm 비키고, 풀린 뒤 처음 자리 1 cm 앞까지 돌아와 다시 막힘: 이어 센다(6 s + 5 s > 10 s)
  for (double t = 1000.0; t <= 1006.0 + 1e-9; t += 0.05) {
    board.mark(key, true, at(t), -0.15 * std::min(1.0, (t - 1000.0) / 3.0), 0.0);
  }
  for (double t = 1006.05; t <= 1008.0 + 1e-9; t += 0.05) {
    board.mark(key, false, at(t), -0.15 + 0.16 * (t - 1006.0) / 2.0, 0.0);
  }
  for (double t = 1008.05; t <= 1011.0 + 1e-9; t += 0.05) {
    board.mark(key, true, at(t), 0.01, 0.0);
  }
  EXPECT_FALSE(c.check(pose));
  EXPECT_EQ(c.cappedCount(), 1);
  board.clear(key);
  // 4 cm만 옮겨 다시 막힘: 이어 센다
  for (double t = 1100.0; t <= 1106.0 + 1e-9; t += 0.05) {
    board.mark(key, true, at(t), 0.0, 0.0);
  }
  board.mark(key, false, at(1106.5), 0.04, 0.0);
  for (double t = 1107.0; t <= 1112.0 + 1e-9; t += 0.05) {
    board.mark(key, true, at(t), 0.04, 0.0);
  }
  EXPECT_FALSE(c.check(pose));
  board.clear(key);
  // 막힌 동안 뒤로 15 cm 비킨 자리에서 잠깐 풀렸다 그대로 다시 막히고, 막힌 채 처음 자리로 돌아와 거기서 잠깐
  // 풀렸다 다시 막히기를 되풀이한다: 두 막기 사이에는 움직이지 않았으니 줄곧 이어 센다
  bool last = true;
  for (double t = 1200.0; t <= 1240.0 + 1e-9; t += 0.05) {
    const double k = std::fmod(t - 1200.0 + 1e-9, 8.0);
    const bool active = !(k >= 3.0 && k < 3.2) && !(k >= 6.8 && k < 7.0);
    double x = 0.0;
    if (k < 3.0) {
      x = -0.05 * k;
    } else if (k < 3.2) {
      x = -0.15;
    } else if (k < 6.8) {
      x = -0.15 + 0.15 * (k - 3.2) / 3.6;
    }
    board.mark(key, active, at(t), x, 0.0);
    last = c.check(pose);
  }
  EXPECT_FALSE(last);
  board.clear(key);
  // 다시 막힌 첫 표시에 자리를 모르면 나아갔다고 보지 않고 이어 센다(뒤에 자리를 알아도 그 막기는 이어진 것).
  // 늦게 견주면 막힌 채 움직인 거리를 진행으로 세고 시작 시각도 늦어진다
  for (double t = 1300.0; t <= 1308.0 + 1e-9; t += 0.05) {
    board.mark(key, true, at(t), 0.0, 0.0);
  }
  for (double t = 1308.05; t <= 1316.0 + 1e-9; t += 0.05) {
    board.mark(key, false, at(t), 0.5 * (t - 1308.0) / 8.0, 0.0);
  }
  board.mark(key, true, at(1316.05));
  for (double t = 1316.1; t <= 1320.0 + 1e-9; t += 0.05) {
    board.mark(key, true, at(t), 0.5, 0.0);
  }
  EXPECT_FALSE(c.check(pose));
  board.clear(key);
}

// 1e-12 m/s 같은 제한에서도 조각의 시간 상한이 rclcpp 시각에 더할 수 있는 값이라 비키기가 예외 없이 이어진다
TEST_F(ShimTest, DodgeSurvivesAVanishingSpeedLimit)
{
  auto shim = make("dodge");
  shim->setSpeedLimit(1e-12, false);
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  ASSERT_NO_THROW(
    drive(*shim, sc, 600, [&](const Trace & run) {return run.phase.back() == Phase::kDodge;}));
  ASSERT_EQ(shim->phase(), Phase::kDodge);
  // 제한이 더 내려가도(1e-12 -> 1e-15) 상한을 다시 잡다가 넘치지 않는다
  shim->setSpeedLimit(1e-15, false);
  Trace r;
  ASSERT_NO_THROW(r = drive(*shim, sc, 10));
  EXPECT_EQ(shim->phase(), Phase::kDodge);
  EXPECT_LE(dodgeSpeedMax(r), 1e-15 + 1e-18);
}

TEST(DeadlineMath, BoundsTheSecondsSoTheyFitAnRclcppTime)
{
  using pode_closing_guard::bounded_deadline_s;
  using pode_closing_guard::kMaxDeadlineS;
  EXPECT_DOUBLE_EQ(bounded_deadline_s(3.5), 3.5);
  EXPECT_DOUBLE_EQ(bounded_deadline_s(-2.0), -2.0);
  EXPECT_DOUBLE_EQ(bounded_deadline_s(3e11), kMaxDeadlineS);
  EXPECT_DOUBLE_EQ(bounded_deadline_s(std::numeric_limits<double>::infinity()), kMaxDeadlineS);
  EXPECT_DOUBLE_EQ(bounded_deadline_s(std::numeric_limits<double>::quiet_NaN()), kMaxDeadlineS);
  EXPECT_DOUBLE_EQ(bounded_deadline_s(-std::numeric_limits<double>::infinity()), -kMaxDeadlineS);
  EXPECT_NO_THROW(rclcpp::Time(1798000000, 0, RCL_ROS_TIME) + rclcpp::Duration::from_seconds(kMaxDeadlineS));
}

TEST(DeadlineMath, SeesADropBetweenTinyScales)
{
  using pode_closing_guard::scale_dropped;
  EXPECT_TRUE(scale_dropped(1e-12, 1e-9));
  EXPECT_TRUE(scale_dropped(0.4, 0.5));
  EXPECT_FALSE(scale_dropped(0.5, 0.5));
  EXPECT_FALSE(scale_dropped(1e-9, 1e-9));
  EXPECT_FALSE(scale_dropped(0.6, 0.5));
  // 셈 오차만큼의 차이는 하락으로 보지 않는다
  EXPECT_FALSE(scale_dropped(0.5 * (1.0 - 1e-12), 0.5));
}

// 기본은 빔 미반환을 모름으로 본다: 반환이 없던 앞에 갑자기 보인 것은 다가온 것으로 치지 않는다.
// closing_unknown_no_return:=false면 지금까지처럼 반환 없음을 2 m 점으로 보아 막는다
std::function<std::vector<Circle>(double, const Pose &)> appearsAhead()
{
  // 벽이 없는 바닥(모든 빔이 반환 없음)에서 t >= 101.5에 앞 0.20 m에 사람이 나타나 그대로 선다
  return [](double t, const Pose & robot) {
           return t >= 101.5 ? std::vector<Circle>{{robot.x + 0.20, 0.0, 0.04}} : std::vector<Circle>{};
         };
}

TEST_F(ShimTest, NoReturnIsUnknownByDefault)
{
  auto shim = make("stop");
  shim->fake->v = 0.0;  // 로봇은 서 있다
  drive(*shim, Scene{{}, appearsAhead()}, 60);
  EXPECT_EQ(shim->stops(), 0);
}

TEST_F(ShimTest, NoReturnIsFarWhenSwitchedOff)
{
  auto shim = make("stop", 1.0, false, {rclcpp::Parameter("closing_unknown_no_return", false)});
  shim->fake->v = 0.0;
  drive(*shim, Scene{{}, appearsAhead()}, 60);
  EXPECT_GE(shim->stops(), 1);
}

// 걸린 뒤 가장 새 스캔에서 걸린 레이가 반환 없음(nan)이나 먼 값이 되면 그 레이는 위협점에서 뺀다(nan 점이 비키기
// 고르기의 위협 중심을 망가뜨리지 않게)
TEST_F(ShimTest, ThreatPointsSkipRaysWithoutAReturnInTheLatestScan)
{
  auto shim = make("dodge");
  size_t caught = 0;
  std::vector<float> latest(pode_closing_guard::kRays, 1.0f);
  std::fill(latest.begin() + 172, latest.begin() + 189, std::nanf(""));
  auto pts = shim->threatsAfter(latest, &caught);
  ASSERT_GE(caught, 2u);
  EXPECT_TRUE(pts.empty());
  // 절반만 nan · 먼 값이면 남은 레이만 위협점이 되고 모두 유한하다
  for (int k = 172; k < 189; ++k) {
    latest[k] = k % 3 == 0 ? std::nanf("") : (k % 3 == 1 ? 0.20f :
      static_cast<float>(pode_closing_guard::kRayFar));
  }
  pts = shim->threatsAfter(latest);
  EXPECT_FALSE(pts.empty());
  for (const auto & q : pts) {
    EXPECT_TRUE(std::isfinite(q.x) && std::isfinite(q.y));
    EXPECT_LT(std::hypot(q.x, q.y), 0.30);
  }
}

// 걸린 레이가 가장 새 스캔에서 모두 반환 없음이면 위협이 어디 있는지 모르니 비키지 않고 선 채 다음 스캔을 기다린다
// (빈 위협을 정면으로 가정하면 보이지 않는 위협 쪽으로 비킬 수 있다). 위협이 보이면 그대로 비킨다
TEST_F(ShimTest, DoesNotDodgeWhileTheThreatIsUnseen)
{
  auto shim = make("dodge");
  std::vector<float> seen(pode_closing_guard::kRays, 1.0f);
  std::fill(seen.begin() + 172, seen.begin() + 189, 0.20f);
  EXPECT_TRUE(shim->dodgesWith(seen));
  std::vector<float> unseen(pode_closing_guard::kRays, 1.0f);
  std::fill(unseen.begin() + 172, unseen.begin() + 189, std::nanf(""));
  EXPECT_FALSE(shim->dodgesWith(unseen));
  EXPECT_EQ(shim->phase(), Phase::kStop);
}

// 아주 낮은 속도 제한도 비키는 속도에 그대로 걸린다
TEST_F(ShimTest, DodgeHonoursATinySpeedLimit)
{
  auto shim = make("dodge");
  shim->setSpeedLimit(1e-5, false);
  const Scene sc{corridorWalls(), walker(1.6, 101.0, 0.10, 0.16)};
  drive(*shim, sc, 600, [&](const Trace & run) {return run.phase.back() == Phase::kDodge;});
  ASSERT_EQ(shim->phase(), Phase::kDodge);
  const auto r = drive(*shim, sc, 10);
  EXPECT_LE(dodgeSpeedMax(r), 1e-5 + 1e-12);
}
