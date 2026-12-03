// DelayCompShim 시험: 설계 문서 8절 2 · 12~14번과 요약 줄 · 예측 토픽
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pode_delay_comp/delay_comp_shim.hpp"
#include "pode_delay_comp/delay_predictor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rcutils/logging.h"
#include "tf2_ros/buffer.h"

using pode_delay_comp::DelayPredictor;
using pode_delay_comp::Prediction;
using pode_delay_comp::State;

namespace
{

constexpr char kName[] = "FollowPathMPPI";

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

builtin_interfaces::msg::Time stampAt(double s)
{
  return rclcpp::Time(static_cast<int64_t>(std::llround(s * 1e9)), RCL_ROS_TIME);
}

// 받은 자세 · 속도의 주소와 값을 남기는 가짜
class FakeController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, std::string n,
    std::shared_ptr<tf2_ros::Buffer>, std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override
  {
    ++configures;
    name = n;
  }
  void cleanup() override {++cleanups;}
  void activate() override {++activates;}
  void deactivate() override {++deactivates;}
  void setPlan(const nav_msgs::msg::Path &) override {++set_plans;}
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & vel,
    nav2_core::GoalChecker * gc) override
  {
    ++computes;
    pose_ptr = &pose;
    vel_ptr = &vel;
    last_pose = pose;
    last_vel = vel;
    last_checker = gc;
    geometry_msgs::msg::TwistStamped out;
    out.twist.linear.x = 0.123;
    out.twist.angular.z = -0.456;
    return out;
  }
  bool cancel() override
  {
    ++cancels;
    return false;  // 기본값 true와 달라야 넘긴 것이 보인다
  }
  void setSpeedLimit(const double &, const bool &) override {++speed_limits;}
  void reset() override {++resets;}

  int configures{0}, cleanups{0}, activates{0}, deactivates{0}, set_plans{0}, computes{0};
  int cancels{0}, speed_limits{0}, resets{0};
  std::string name;
  const geometry_msgs::msg::PoseStamped * pose_ptr{nullptr};
  const geometry_msgs::msg::Twist * vel_ptr{nullptr};
  geometry_msgs::msg::PoseStamped last_pose;
  geometry_msgs::msg::Twist last_vel;
  nav2_core::GoalChecker * last_checker{nullptr};
};

// 안쪽을 가짜로, 시계를 고정값으로 바꾼다
class Probe : public pode_delay_comp::DelayCompShim
{
public:
  std::shared_ptr<FakeController> fake = std::make_shared<FakeController>();
  std::string requested_type;
  double fake_now{100.0};

  bool hasSubscription() const {return twist_sub_ || stamped_sub_;}
  bool hasPredPublisher() const {return pred_pub_ != nullptr;}
  std::size_t historySize()
  {
    std::lock_guard<std::mutex> lock(hist_mutex_);
    return predictor_.size();
  }
  const std::string & summaryLine() const {return last_summary_line_;}

protected:
  nav2_core::Controller::Ptr createInner(const std::string & type) override
  {
    requested_type = type;
    return fake;
  }
  double nowSec() override {return fake_now;}
};

// 받을 때까지 call()을 거듭 부르며 돌린다
template<typename Msg>
class Listener
{
public:
  explicit Listener(const std::string & topic)
  {
    node_ = std::make_shared<rclcpp::Node>("dc_listener");
    sub_ = node_->create_subscription<Msg>(
      topic, 10, [this](typename Msg::ConstSharedPtr m) {
        ++count;
        last = *m;
      });
    exec_.add_node(node_);
  }
  template<typename F>
  bool waitFor(F call, double timeout_s = 5.0)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (count == 0 && std::chrono::steady_clock::now() < end) {
      call();
      exec_.spin_some(std::chrono::milliseconds(20));
    }
    return count > 0;
  }
  int count{0};
  Msg last;

private:
  rclcpp::Node::SharedPtr node_;
  typename rclcpp::Subscription<Msg>::SharedPtr sub_;
  rclcpp::executors::SingleThreadedExecutor exec_;
};

class ShimTest : public ::testing::Test
{
protected:
  void make(const std::vector<rclcpp::Parameter> & extra)
  {
    const std::string n = kName;
    std::vector<rclcpp::Parameter> params{{n + ".inner_controller", std::string("fake::Ctl")}};
    params.insert(params.end(), extra.begin(), extra.end());
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(params);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("dc_test", opts);
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    shim_ = std::make_shared<Probe>();
    shim_->configure(node_, kName, tf_, nullptr);
    shim_->activate();
  }

  void makeEnabled()
  {
    const std::string n = kName;
    make({{n + ".delay_comp_enabled", true}, {n + ".delay_comp_delay_s", 0.055},
        {n + ".delay_comp_tau_s", 0.065}, {n + ".delay_comp_use_stamp_age", true}});
  }

  // cmd_vel을 내고 기록에 들어올 때까지 시험 노드를 돌린다
  bool sendCmd(double v, double w)
  {
    auto pub_node = std::make_shared<rclcpp::Node>("dc_cmd_pub");
    auto pub = pub_node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node_->get_node_base_interface());
    geometry_msgs::msg::Twist m;
    m.linear.x = v;
    m.angular.z = w;
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (shim_->historySize() == 0 && std::chrono::steady_clock::now() < end) {
      pub->publish(m);
      exec.spin_some(std::chrono::milliseconds(20));
    }
    exec.remove_node(node_->get_node_base_interface());
    return shim_->historySize() > 0;
  }

  geometry_msgs::msg::PoseStamped pose(double stamp)
  {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "odom";
    p.header.stamp = stampAt(stamp);
    p.pose.position.x = 1.0;
    p.pose.position.y = 2.0;
    p.pose.position.z = 0.3;
    p.pose.orientation.z = std::sin(0.15);
    p.pose.orientation.w = std::cos(0.15);  // yaw 0.3
    return p;
  }

  geometry_msgs::msg::Twist vel()
  {
    geometry_msgs::msg::Twist v;
    v.linear.x = 0.05;
    v.linear.y = 0.01;
    v.angular.z = 0.2;
    return v;
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<Probe> shim_;
};

}  // namespace

// 2: 끄면 구독 없이 같은 객체를 넘긴다
TEST_F(ShimTest, DisabledPassesInputObjects)
{
  make({});
  auto & f = *shim_->fake;
  EXPECT_EQ(shim_->requested_type, "fake::Ctl");
  EXPECT_EQ(f.name, kName);  // 같은 이름으로: 안쪽 파라미터를 그대로 읽는다
  EXPECT_FALSE(shim_->hasSubscription());
  EXPECT_FALSE(shim_->hasPredPublisher());
  const auto p = pose(99.97);
  const auto v = vel();
  const auto cmd = shim_->computeVelocityCommands(p, v, nullptr);
  EXPECT_EQ(f.pose_ptr, &p);
  EXPECT_EQ(f.vel_ptr, &v);
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.123);
  shim_->deactivate();
  EXPECT_NE(
    shim_->summaryLine().find("calls=1 predicted=0 unknown_cmd=0 stamp_bad=0 "),
    std::string::npos) << shim_->summaryLine();
}

// 켰어도 d = 0이고 나이를 안 쓰면 예측 구간이 0: 같은 객체
TEST_F(ShimTest, ZeroHorizonPassesInputObjects)
{
  const std::string n = kName;
  make({{n + ".delay_comp_enabled", true}, {n + ".delay_comp_delay_s", 0.0},
      {n + ".delay_comp_use_stamp_age", false}});
  EXPECT_TRUE(shim_->hasSubscription());
  const auto p = pose(99.97);
  const auto v = vel();
  shim_->computeVelocityCommands(p, v, nullptr);
  EXPECT_EQ(shim_->fake->pose_ptr, &p);
  EXPECT_EQ(shim_->fake->vel_ptr, &v);
  shim_->deactivate();
  EXPECT_NE(shim_->summaryLine().find("calls=1 predicted=0 "), std::string::npos)
    << shim_->summaryLine();
}

// 12: 켜면 예측기 결과를 넘기고 머리 · z · 다른 성분은 그대로, 명령은 그대로
TEST_F(ShimTest, EnabledHandsPrediction)
{
  makeEnabled();
  auto & f = *shim_->fake;
  ASSERT_TRUE(shim_->hasSubscription());
  ASSERT_TRUE(sendCmd(0.1, 0.5));  // 시각 100.0으로 기록
  shim_->fake_now = 100.1;
  const auto p = pose(100.07);
  const auto v = vel();

  DelayPredictor ref{DelayPredictor::Params()};
  ref.add(100.0, 0.1, 0.5);
  State s0;
  s0.x = 1.0;
  s0.y = 2.0;
  s0.yaw = yawOf(p.pose.orientation);
  s0.v = 0.05;
  s0.w = 0.2;
  const Prediction want = ref.predictAt(s0, 100.1, rclcpp::Time(p.header.stamp).seconds());
  ASSERT_NEAR(want.t1 - want.t0, 0.085, 1e-6);
  ASSERT_FALSE(want.unknown);

  Listener<nav_msgs::msg::Odometry> pred(std::string("/") + kName + "/delay_comp_pred");
  geometry_msgs::msg::TwistStamped cmd;
  ASSERT_TRUE(pred.waitFor([&]() {cmd = shim_->computeVelocityCommands(p, v, nullptr);}));

  EXPECT_NE(f.pose_ptr, &p);
  EXPECT_DOUBLE_EQ(f.last_pose.pose.position.x, want.state.x);
  EXPECT_DOUBLE_EQ(f.last_pose.pose.position.y, want.state.y);
  EXPECT_NEAR(yawOf(f.last_pose.pose.orientation), want.state.yaw, 1e-12);
  EXPECT_DOUBLE_EQ(f.last_pose.pose.position.z, 0.3);
  EXPECT_EQ(f.last_pose.header.frame_id, "odom");
  EXPECT_EQ(f.last_pose.header.stamp, p.header.stamp);
  EXPECT_DOUBLE_EQ(f.last_vel.linear.x, want.state.v);
  EXPECT_DOUBLE_EQ(f.last_vel.angular.z, want.state.w);
  EXPECT_DOUBLE_EQ(f.last_vel.linear.y, 0.01);
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.123);
  EXPECT_DOUBLE_EQ(cmd.twist.angular.z, -0.456);

  // 예측 토픽: 머리 시각 t1, 자세 · 속도 = 예측값
  EXPECT_EQ(pred.last.header.stamp, stampAt(want.t1));
  EXPECT_EQ(pred.last.header.frame_id, "odom");
  EXPECT_DOUBLE_EQ(pred.last.pose.pose.position.x, want.state.x);
  EXPECT_NEAR(yawOf(pred.last.pose.pose.orientation), want.state.yaw, 1e-12);
  EXPECT_DOUBLE_EQ(pred.last.twist.twist.angular.z, want.state.w);

  shim_->deactivate();
  const std::regex line(
    R"(^delay_comp FollowPathMPPI: calls=(\d+) predicted=\1 unknown_cmd=0 stamp_bad=0 )"
    R"(horizon_ms_mean=85\.0 dyaw_abs_mean=\d+\.\d{4} predict_us_mean=\d+\.\d )"
    R"(predict_us_max=\d+\.\d predict_over_500us=\d+$)");
  EXPECT_TRUE(std::regex_match(shim_->summaryLine(), line)) << shim_->summaryLine();
}

// 8(플러그인): 기록이 없으면 모름으로 센다. reset은 기록을 지우지 않는다
TEST_F(ShimTest, UnknownCountedAndResetKeepsHistory)
{
  makeEnabled();
  shim_->computeVelocityCommands(pose(99.98), vel(), nullptr);
  ASSERT_TRUE(sendCmd(0.1, 0.0));
  shim_->reset();
  EXPECT_EQ(shim_->fake->resets, 1);
  EXPECT_EQ(shim_->historySize(), 1u);
  shim_->deactivate();
  EXPECT_NE(
    shim_->summaryLine().find("calls=1 predicted=1 unknown_cmd=1 stamp_bad=0 "),
    std::string::npos) << shim_->summaryLine();
}

// 명령이 끊겨도 보관 길이를 넘긴 기록은 예측 전에 지운다
TEST_F(ShimTest, OldHistoryPrunedBeforePredict)
{
  const std::string n = kName;
  make({{n + ".delay_comp_enabled", true}, {n + ".delay_comp_cmd_hold_s", 2.0},
      {n + ".delay_comp_history_s", 1.0}});
  ASSERT_TRUE(sendCmd(0.1, 0.0));
  shim_->fake_now += 1.5;
  shim_->computeVelocityCommands(pose(shim_->fake_now - 0.02), vel(), nullptr);
  EXPECT_EQ(shim_->historySize(), 0u);
  shim_->deactivate();
  EXPECT_NE(shim_->summaryLine().find("calls=1 predicted=1 unknown_cmd=1 "), std::string::npos)
    << shim_->summaryLine();
}

// 10(플러그인): 머리 시각 0 · 미래는 stamp_bad로 센다
TEST_F(ShimTest, BadStampsCounted)
{
  makeEnabled();
  shim_->computeVelocityCommands(pose(0.0), vel(), nullptr);
  shim_->computeVelocityCommands(pose(100.02), vel(), nullptr);
  shim_->computeVelocityCommands(pose(99.98), vel(), nullptr);
  shim_->deactivate();
  EXPECT_NE(shim_->summaryLine().find("calls=3 predicted=3 unknown_cmd=3 stamp_bad=2 "),
    std::string::npos) << shim_->summaryLine();
}

TEST_F(ShimTest, ForwardsLifecycleAndCalls)
{
  make({});
  auto & f = *shim_->fake;
  EXPECT_EQ(f.configures, 1);
  EXPECT_EQ(f.activates, 1);
  shim_->setPlan(nav_msgs::msg::Path());
  EXPECT_FALSE(shim_->cancel());
  shim_->setSpeedLimit(0.5, true);
  shim_->reset();
  shim_->deactivate();
  shim_->cleanup();
  EXPECT_EQ(f.set_plans, 1);
  EXPECT_EQ(f.cancels, 1);
  EXPECT_EQ(f.speed_limits, 1);
  EXPECT_EQ(f.resets, 1);
  EXPECT_EQ(f.deactivates, 1);
  EXPECT_EQ(f.cleanups, 1);
}

// 13: inner_controller 없음 · 자기 자신 · 범위 밖 d, τ는 거절(안쪽을 만들기 전에)
TEST(Configure, RejectsBadParameters)
{
  const std::string ok = "fake::Ctl";
  const std::vector<std::vector<rclcpp::Parameter>> bad{
    {},
    {{"X.inner_controller", std::string("pode_delay_comp::DelayCompShim")}},
    {{"X.inner_controller", ok}, {"X.delay_comp_delay_s", -0.01}},
    {{"X.inner_controller", ok}, {"X.delay_comp_delay_s", 0.51}},
    {{"X.inner_controller", ok}, {"X.delay_comp_tau_s", -0.01}},
    {{"X.inner_controller", ok}, {"X.delay_comp_tau_s", 1.01}},
  };
  int i = 0;
  for (const auto & params : bad) {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(params);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "dc_bad_" + std::to_string(i), opts);
    auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    Probe shim;
    EXPECT_THROW(shim.configure(node, "X", tf, nullptr), std::runtime_error) << i;
    EXPECT_TRUE(shim.requested_type.empty()) << i;
    ++i;
  }
  // 범위 끝은 받는다
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"X.inner_controller", ok},
      {"X.delay_comp_delay_s", 0.5}, {"X.delay_comp_tau_s", 0.0}});
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("dc_edge", opts);
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  Probe shim;
  EXPECT_NO_THROW(shim.configure(node, "X", tf, nullptr));
  EXPECT_EQ(shim.requested_type, ok);
}

// 요약 줄 수준: summary_level warn이면 WARN, 아니면 INFO
namespace
{
std::vector<std::pair<int, std::string>> g_logged;
rcutils_logging_output_handler_t g_prev_handler = nullptr;

void captureHandler(
  const rcutils_log_location_t * location, int severity, const char * name,
  rcutils_time_point_value_t timestamp, const char * format, va_list * args)
{
  va_list copy;
  va_copy(copy, *args);
  char buf[512];
  std::vsnprintf(buf, sizeof(buf), format, copy);
  va_end(copy);
  if (std::string(buf).rfind("delay_comp ", 0) == 0) {
    g_logged.emplace_back(severity, buf);
  }
  if (g_prev_handler) {
    g_prev_handler(location, severity, name, timestamp, format, args);
  }
}
}  // namespace

class SummaryLevelTest : public ShimTest, public ::testing::WithParamInterface<std::string>
{
protected:
  void SetUp() override
  {
    g_logged.clear();
    g_prev_handler = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(captureHandler);
  }
  void TearDown() override {rcutils_logging_set_output_handler(g_prev_handler);}
};

TEST_P(SummaryLevelTest, SummaryAtLevel)
{
  const std::string level = GetParam();
  if (level.empty()) {
    make({});
  } else {
    make({{std::string(kName) + ".summary_level", level}});
  }
  shim_->deactivate();
  ASSERT_EQ(g_logged.size(), 1u);
  EXPECT_EQ(
    g_logged[0].first, level == "warn" ? RCUTILS_LOG_SEVERITY_WARN : RCUTILS_LOG_SEVERITY_INFO);
}

// ""는 파라미터를 주지 않은 경우(기본 info)
INSTANTIATE_TEST_SUITE_P(Levels, SummaryLevelTest, ::testing::Values("", "info", "warn"));

// ---- controller_server처럼 이름으로 ----

TEST(Plugin, LoadsByName)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  EXPECT_NO_THROW({
    auto c = loader.createSharedInstance("pode_delay_comp::DelayCompShim");
    EXPECT_NE(c, nullptr);
  });
}

// 14: RotationShim → TimingShim → DelayCompShim → MPPI를 같은 이름으로 겹쳐 불러온다
TEST(Plugin, NestedRotationTimingDelayCompMppi)
{
  const std::string n = kName;
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
    {"controller_frequency", 20.0},  // MPPI는 model_dt 0.05 이하를 요구
    {n + ".primary_controller", std::string("pode_timing_shim::TimingShim")},
    {n + ".timed_controller", std::string("pode_delay_comp::DelayCompShim")},
    {n + ".inner_controller", std::string("nav2_mppi_controller::MPPIController")},
    {n + ".delay_comp_enabled", true},
    {n + ".angular_dist_threshold", 0.785},
    {n + ".forward_sampling_distance", 0.3},
    {n + ".rotate_to_heading_angular_vel", 1.0},
    {n + ".max_angular_accel", 3.2},
  });
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("dc_nested", opts);
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf->setUsingDedicatedThread(true);
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("dc_nested_costmap");
  costmap->set_parameter(rclcpp::Parameter("global_frame", std::string("map")));
  costmap->on_configure(rclcpp_lifecycle::State());

  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  auto shim = loader.createSharedInstance(
    "nav2_rotation_shim_controller::RotationShimController");
  ASSERT_NO_THROW(shim->configure(node, kName, tf, costmap));
  EXPECT_NO_THROW(shim->activate());
  EXPECT_NO_THROW(shim->deactivate());
  EXPECT_NO_THROW(shim->cleanup());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
