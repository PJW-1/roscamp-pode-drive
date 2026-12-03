#include "pode_delay_comp/delay_comp_shim.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <stdexcept>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pode_delay_comp
{

using nav2_util::declare_parameter_if_not_declared;
using rclcpp::ParameterValue;

namespace
{
constexpr char kSelf[] = "pode_delay_comp::DelayCompShim";

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// z축으로 dyaw만큼 돌린다(roll · pitch는 그대로)
geometry_msgs::msg::Quaternion rotateYaw(const geometry_msgs::msg::Quaternion & q, double dyaw)
{
  const double c = std::cos(0.5 * dyaw);
  const double s = std::sin(0.5 * dyaw);
  geometry_msgs::msg::Quaternion o;
  o.w = c * q.w - s * q.z;
  o.x = c * q.x - s * q.y;
  o.y = c * q.y + s * q.x;
  o.z = c * q.z + s * q.w;
  return o;
}
}  // namespace

DelayCompShim::DelayCompShim()
: loader_("nav2_core", "nav2_core::Controller")
{
}

nav2_core::Controller::Ptr DelayCompShim::createInner(const std::string & type)
{
  return loader_.createSharedInstance(type);
}

double DelayCompShim::nowSec()
{
  return clock_->now().seconds();
}

// ---- 수명 주기 ----

void DelayCompShim::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("DelayCompShim: unable to lock node");
  }
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  // 겹친 shim들이 같은 namespace를 읽으므로 delay_comp_ 접두어
  const std::string n = name + ".";
  declare_parameter_if_not_declared(node, n + "inner_controller", ParameterValue(std::string("")));
  declare_parameter_if_not_declared(node, n + "delay_comp_enabled", ParameterValue(false));
  declare_parameter_if_not_declared(node, n + "delay_comp_delay_s", ParameterValue(0.055));
  declare_parameter_if_not_declared(node, n + "delay_comp_tau_s", ParameterValue(0.065));
  declare_parameter_if_not_declared(node, n + "delay_comp_use_stamp_age", ParameterValue(true));
  declare_parameter_if_not_declared(node, n + "delay_comp_age_max_s", ParameterValue(0.1));
  declare_parameter_if_not_declared(
    node, n + "delay_comp_cmd_topic", ParameterValue(std::string("cmd_vel")));
  declare_parameter_if_not_declared(node, n + "delay_comp_cmd_hold_s", ParameterValue(0.2));
  declare_parameter_if_not_declared(node, n + "delay_comp_history_s", ParameterValue(1.0));
  declare_parameter_if_not_declared(node, n + "summary_level", ParameterValue(std::string("info")));

  const std::string inner_type = node->get_parameter(n + "inner_controller").as_string();
  enabled_ = node->get_parameter(n + "delay_comp_enabled").as_bool();
  DelayPredictor::Params p;
  p.delay_s = node->get_parameter(n + "delay_comp_delay_s").as_double();
  p.tau_s = node->get_parameter(n + "delay_comp_tau_s").as_double();
  p.use_stamp_age = node->get_parameter(n + "delay_comp_use_stamp_age").as_bool();
  p.age_max_s = node->get_parameter(n + "delay_comp_age_max_s").as_double();
  p.cmd_hold_s = node->get_parameter(n + "delay_comp_cmd_hold_s").as_double();
  p.history_s = node->get_parameter(n + "delay_comp_history_s").as_double();
  const std::string topic = node->get_parameter(n + "delay_comp_cmd_topic").as_string();
  summary_warn_ = node->get_parameter(n + "summary_level").as_string() == "warn";

  if (inner_type.empty()) {
    throw std::runtime_error("DelayCompShim " + name + ": parameter inner_controller is required");
  }
  if (inner_type == kSelf) {
    throw std::runtime_error("DelayCompShim " + name + ": inner_controller must not be DelayCompShim");
  }
  if (!(p.delay_s >= 0.0 && p.delay_s <= 0.5)) {
    throw std::runtime_error("DelayCompShim " + name + ": delay_comp_delay_s must be in [0, 0.5]");
  }
  if (!(p.tau_s >= 0.0 && p.tau_s <= 1.0)) {
    throw std::runtime_error("DelayCompShim " + name + ": delay_comp_tau_s must be in [0, 1.0]");
  }

  // 안쪽 controller는 같은 이름으로: 그 파라미터를 그대로 읽는다
  inner_ = createInner(inner_type);
  inner_->configure(parent, name, tf, costmap_ros);

  {
    std::lock_guard<std::mutex> lock(hist_mutex_);
    predictor_ = DelayPredictor(p);
  }

  if (enabled_) {
    declare_parameter_if_not_declared(node, "enable_stamped_cmd_vel", ParameterValue(false));
    const bool stamped = node->get_parameter("enable_stamped_cmd_vel").as_bool();
    if (stamped) {
      stamped_sub_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
        topic, rclcpp::QoS(10),
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
          onCmd(m->twist.linear.x, m->twist.angular.z);
        });
    } else {
      twist_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
        topic, rclcpp::QoS(10),
        [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
          onCmd(m->linear.x, m->angular.z);
        });
    }
    pred_pub_ = node->create_publisher<nav_msgs::msg::Odometry>(name + "/delay_comp_pred", 10);
    RCLCPP_INFO(logger_,
      "%s: delay compensation for %s on (d %.3f s, tau %.3f s, stamp age %s max %.3f s, "
      "cmd %s%s, hold %.3f s, history %.2f s)",
      name.c_str(), inner_type.c_str(), p.delay_s, p.tau_s, p.use_stamp_age ? "on" : "off",
      p.age_max_s, topic.c_str(), stamped ? " stamped" : "", p.cmd_hold_s, p.history_s);
  } else {
    RCLCPP_INFO(logger_, "%s: delay compensation for %s off (pass-through)",
      name.c_str(), inner_type.c_str());
  }
}

void DelayCompShim::cleanup()
{
  if (inner_) {
    inner_->cleanup();
  }
  inner_.reset();
  twist_sub_.reset();
  stamped_sub_.reset();
  pred_pub_.reset();
}

void DelayCompShim::activate()
{
  inner_->activate();
  if (pred_pub_) {
    pred_pub_->on_activate();
  }
}

void DelayCompShim::deactivate()
{
  inner_->deactivate();
  if (pred_pub_) {
    pred_pub_->on_deactivate();
  }
  std::lock_guard<std::mutex> lock(stats_mutex_);
  const double np = predicted_ > 0 ? static_cast<double>(predicted_) : 1.0;
  const double nr = predict_runs_ > 0 ? static_cast<double>(predict_runs_) : 1.0;
  char buf[512];
  std::snprintf(buf, sizeof(buf),
    "delay_comp %s: calls=%zu predicted=%zu unknown_cmd=%zu stamp_bad=%zu horizon_ms_mean=%.1f "
    "dyaw_abs_mean=%.4f predict_us_mean=%.1f predict_us_max=%.1f predict_over_500us=%zu",
    plugin_name_.c_str(), calls_, predicted_, unknown_, stamp_bad_,
    horizon_s_sum_ / np * 1000.0, dyaw_abs_sum_ / np, predict_us_sum_ / nr, predict_us_max_,
    predict_over_500us_);
  last_summary_line_ = buf;
  logSummary(last_summary_line_);
}

// ---- 넘기기 ----

void DelayCompShim::setPlan(const nav_msgs::msg::Path & path)
{
  inner_->setPlan(path);
}

geometry_msgs::msg::TwistStamped DelayCompShim::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  if (!enabled_) {
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      ++calls_;
    }
    return inner_->computeVelocityCommands(pose, velocity, goal_checker);
  }

  State s0;
  s0.x = pose.pose.position.x;
  s0.y = pose.pose.position.y;
  s0.yaw = yawOf(pose.pose.orientation);
  s0.v = velocity.linear.x;
  s0.w = velocity.angular.z;
  const double now = nowSec();
  const double stamp = rclcpp::Time(pose.header.stamp).seconds();

  const auto start = Clock::now();
  Prediction r;
  {
    std::lock_guard<std::mutex> lock(hist_mutex_);
    // 명령이 끊겨도 보관 길이를 넘긴 기록은 쓰지 않는다
    predictor_.prune(now);
    r = predictor_.predictAt(s0, now, stamp);
  }
  const double us = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
  const bool moved = r.t1 > r.t0;

  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++calls_;
    ++predict_runs_;
    predict_us_sum_ += us;
    predict_us_max_ = std::max(predict_us_max_, us);
    if (us > 500.0) {
      ++predict_over_500us_;
    }
    if (r.stamp_bad) {
      ++stamp_bad_;
    }
    if (moved) {
      ++predicted_;
      horizon_s_sum_ += r.t1 - r.t0;
      dyaw_abs_sum_ += std::abs(r.state.yaw - s0.yaw);
      if (r.unknown) {
        ++unknown_;
      }
    }
  }
  if (!moved) {
    return inner_->computeVelocityCommands(pose, velocity, goal_checker);
  }
  if (r.unknown) {
    RCLCPP_WARN_THROTTLE(logger_, steady_ros_clock_, 5000,
      "%s: no recent command on the command topic, holding velocity in prediction",
      plugin_name_.c_str());
  }

  // x · y · yaw만 바꾸고 머리 · z는 그대로
  geometry_msgs::msg::PoseStamped pose_pred = pose;
  pose_pred.pose.position.x = r.state.x;
  pose_pred.pose.position.y = r.state.y;
  pose_pred.pose.orientation = rotateYaw(pose.pose.orientation, r.state.yaw - s0.yaw);
  geometry_msgs::msg::Twist vel_pred = velocity;
  vel_pred.linear.x = r.state.v;
  vel_pred.angular.z = r.state.w;

  if (pred_pub_ && pred_pub_->is_activated()) {
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = pose.header.frame_id;
    odom.header.stamp = rclcpp::Time(
      static_cast<int64_t>(std::llround(r.t1 * 1e9)), clock_->get_clock_type());
    odom.pose.pose = pose_pred.pose;
    odom.twist.twist = vel_pred;
    pred_pub_->publish(odom);
  }

  return inner_->computeVelocityCommands(pose_pred, vel_pred, goal_checker);
}

bool DelayCompShim::cancel()
{
  return inner_->cancel();
}

void DelayCompShim::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  inner_->setSpeedLimit(speed_limit, percentage);
}

void DelayCompShim::reset()
{
  // 이미 나간 명령은 goal이 바뀌어도 먹히므로 기록은 지우지 않는다
  inner_->reset();
}

// ---- 기록 ----

void DelayCompShim::onCmd(double v, double w)
{
  const double now = nowSec();
  std::lock_guard<std::mutex> lock(hist_mutex_);
  predictor_.add(now, v, w);
  predictor_.prune(now);
}

void DelayCompShim::logSummary(const std::string & line)
{
  if (summary_warn_) {
    RCLCPP_WARN(logger_, "%s", line.c_str());
  } else {
    RCLCPP_INFO(logger_, "%s", line.c_str());
  }
}

}  // namespace pode_delay_comp

PLUGINLIB_EXPORT_CLASS(pode_delay_comp::DelayCompShim, nav2_core::Controller)
