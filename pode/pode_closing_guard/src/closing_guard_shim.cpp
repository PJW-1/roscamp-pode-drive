#include "pode_closing_guard/closing_guard_shim.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pode_closing_guard/guard_board.hpp"
#include "tf2/utils.h"

namespace pode_closing_guard
{

using nav2_util::declare_parameter_if_not_declared;
using rclcpp::ParameterValue;

namespace
{
constexpr char kSelf[] = "pode_closing_guard::ClosingGuardShim";
constexpr double kPi = 3.14159265358979323846;
constexpr double kPauseS = 0.5;  // 이보다 오래 불리지 않았으면 지난 일은 끝난 것으로 본다(goal 사이)
constexpr double kRetryS = 0.5;  // 비킬 곳이 없을 때 다시 재는 간격
constexpr double kExtendStep = 0.05;  // 비키는 중 계속 다가오면 한 번에 늘리는 길이(m)
constexpr double kSelfMatchM = 0.01;  // 자기 반환으로 적은 레이가 이만큼 안의 같은 거리면 여전히 자기 반환

double wrap(double a) {return std::remainder(a, 2.0 * kPi);}

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

ClosingGuardShim::ClosingGuardShim()
: loader_("nav2_core", "nav2_core::Controller")
{
}

nav2_core::Controller::Ptr ClosingGuardShim::createInner(const std::string & type)
{
  return loader_.createSharedInstance(type);
}

const char * ClosingGuardShim::phaseName(Phase phase)
{
  switch (phase) {
    case Phase::kIdle: return "idle";
    case Phase::kStop: return "stop";
    case Phase::kDodge: return "dodge";
    case Phase::kWait: return "wait";
  }
  return "?";
}

// ---- 수명 주기 ----
void ClosingGuardShim::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("ClosingGuardShim: unable to lock node");
  }
  plugin_name_ = name;
  key_ = node->get_fully_qualified_name();
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  global_frame_ = costmap_ros->getGlobalFrameID();
  base_frame_ = costmap_ros->getBaseFrameID();

  const std::string n = name + ".";
  const auto str = [&](const char * key, const std::string & def) {
      declare_parameter_if_not_declared(node, n + key, ParameterValue(def));
      return node->get_parameter(n + key).as_string();
    };
  const auto num = [&](const char * key, double def) {
      declare_parameter_if_not_declared(node, n + key, ParameterValue(def));
      return node->get_parameter(n + key).as_double();
    };
  const auto integer = [&](const char * key, int def) {
      declare_parameter_if_not_declared(node, n + key, ParameterValue(def));
      return static_cast<int>(node->get_parameter(n + key).as_int());
    };
  const auto flag = [&](const char * key, bool def) {
      declare_parameter_if_not_declared(node, n + key, ParameterValue(def));
      return node->get_parameter(n + key).as_bool();
    };
  const std::string type = str("closing_guard_inner_controller", "");
  if (type.empty() || type == kSelf) {
    throw std::runtime_error(
      "ClosingGuardShim " + name + ": closing_guard_inner_controller must name another controller");
  }
  const std::string mode = str("closing_guard_mode", "stop");
  if (mode == "stop") {
    mode_ = Mode::kStop;
  } else if (mode == "dodge") {
    mode_ = Mode::kDodge;
  } else {
    throw std::runtime_error(
      "ClosingGuardShim " + name + ": closing_guard_mode must be stop or dodge, got " + mode);
  }
  ClosingParams cp;
  cp.stop_range = num("closing_stop_range", 0.26);
  cp.half_width_deg = num("closing_half_width_deg", cp.half_width_deg);
  cp.lookback_s = num("closing_lookback_s", cp.lookback_s);
  cp.spread_deg = num("closing_spread_deg", cp.spread_deg);
  cp.closing_mps = num("closing_mps", cp.closing_mps);
  cp.hold_s = num("closing_hold_s", cp.hold_s);
  cp.min_rays = integer("closing_min_rays", cp.min_rays);
  // 빔 미반환은 모름(기본 켬): 실물 기록 재생에서 괜히 멈춤을 가장 줄이면서 정당한 멈춤을 가장 많이 남긴 후보
  // (results/2026-12-23/closing_guard README 3.3절의 고르는 규칙으로 고른 A)
  cp.unknown_no_return = flag("closing_unknown_no_return", true);
  if (!(std::isfinite(cp.stop_range) && cp.stop_range > 0.0 && cp.stop_range <= 1.0)) {
    throw std::runtime_error(
      "ClosingGuardShim " + name + ": closing_stop_range must be in (0, 1] (turn the guard off by "
      "not wrapping the controller)");
  }
  guard_ = ClosingGuard(cp);  // 나머지 값 검사는 ClosingGuard가 한다
  dodge_.speed = num("closing_dodge_speed", dodge_.speed);
  dodge_.back_m = num("closing_dodge_back_m", dodge_.back_m);
  dodge_.side_m = num("closing_dodge_side_m", dodge_.side_m);
  dodge_.arc_w = num("closing_dodge_arc_w", dodge_.arc_w);
  dodge_.turn_w = num("closing_dodge_turn_w", dodge_.turn_w);
  dodge_.margin_m = num("closing_dodge_margin_m", dodge_.margin_m);
  dodge_.keep_m = num("closing_dodge_keep_m", dodge_.keep_m);
  dodge_.self_m = num("closing_dodge_self_m", dodge_.self_m);
  check_dodge_params(dodge_);
  dodge_after_s_ = num("closing_dodge_after_s", dodge_after_s_);
  clear_s_ = num("closing_dodge_clear_s", clear_s_);
  dodge_max_ = integer("closing_dodge_max", dodge_max_);
  max_total_m_ = num("closing_dodge_max_total_m", max_total_m_);
  use_costmap_ = flag("closing_dodge_use_costmap", use_costmap_);
  scan_age_max_ = num("closing_dodge_scan_age_s", scan_age_max_);
  summary_s_ = num("closing_summary_s", summary_s_);
  const auto check = [&](bool ok, const char * what) {
      if (!ok) {
        throw std::runtime_error("ClosingGuardShim " + name + ": " + what);
      }
    };
  check(std::isfinite(dodge_after_s_) && dodge_after_s_ >= 0.0 && dodge_after_s_ <= 10.0,
    "closing_dodge_after_s must be in [0, 10]");
  check(std::isfinite(clear_s_) && clear_s_ >= 0.0 && clear_s_ <= 10.0,
    "closing_dodge_clear_s must be in [0, 10]");
  check(dodge_max_ >= 1 && dodge_max_ <= 20, "closing_dodge_max must be in [1, 20]");
  check(std::isfinite(max_total_m_) && max_total_m_ > 0.0 && max_total_m_ <= 3.0,
    "closing_dodge_max_total_m must be in (0, 3]");
  check(std::isfinite(summary_s_) && summary_s_ > 0.0, "closing_summary_s must be > 0");
  check(std::isfinite(scan_age_max_) && scan_age_max_ >= 0.05 && scan_age_max_ <= 2.0,
    "closing_dodge_scan_age_s must be in [0.05, 2]");
  self_mask_.assign(kRays, std::numeric_limits<float>::quiet_NaN());

  footprint_.clear();
  for (const auto & q : costmap_ros->getRobotFootprint()) {
    footprint_.push_back({q.x, q.y});
  }

  // 안쪽 controller는 같은 이름으로: 그 파라미터를 같은 블록에서 그대로 읽는다
  inner_ = createInner(type);
  inner_->configure(parent, name, tf, costmap_ros);

  sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    str("closing_scan_topic", "scan"), rclcpp::SensorDataQoS().keep_last(1),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {onScan(m);});
  state_pub_ = node->create_publisher<std_msgs::msg::String>(
    str("closing_state_topic", "closing_guard/state"), rclcpp::QoS(5));
  RCLCPP_INFO(
    logger_, "closing guard: %s %s, stop %.3f m within %.1f deg (lookback %.2f s, closing %.3f m/s, "
    "hold %.2f s, min rays %d, no return %s)%s, inner %s", name.c_str(), mode.c_str(), cp.stop_range,
    cp.half_width_deg, cp.lookback_s, cp.closing_mps, cp.hold_s, cp.min_rays,
    cp.unknown_no_return ? "unknown" : "far",
    mode_ == Mode::kDodge ? ", dodge after a stand of the given seconds" : "", type.c_str());
}

void ClosingGuardShim::cleanup()
{
  inner_->cleanup();
  inner_.reset();
  sub_.reset();
  state_pub_.reset();
  GuardBoard::instance().clear(key_);
}

void ClosingGuardShim::activate()
{
  state_pub_->on_activate();
  announce_ = true;  // 다시 켜면 첫 계산 주기에 지금 상태를 한 번 낸다
  inner_->activate();
}

void ClosingGuardShim::deactivate()
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    endEpisode(clock_->now(), "deactivate");
  }
  inner_->deactivate();
  state_pub_->on_deactivate();
}

bool ClosingGuardShim::cancel()
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    endEpisode(clock_->now(), "cancel");
  }
  return inner_->cancel();
}

void ClosingGuardShim::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    speed_limit_ = speed_limit;
    speed_percent_ = percentage;
  }
  inner_->setSpeedLimit(speed_limit, percentage);
}

// Nav2 속도 제한(0 = 제한 없음)을 비키는 속도에도 건다. 비율이면 비키는 속도에 대한 비율로 본다.
// 돌려주는 값은 계획 속도(closing_dodge_speed)에 곱할 비율(0, 1]
double ClosingGuardShim::speedScale() const
{
  if (!(speed_limit_ > 0.0)) {
    return 1.0;
  }
  // 제한이 양수면 비율도 양수다(아주 낮은 제한도 그대로 따른다)
  if (speed_percent_) {
    return std::min(1.0, speed_limit_ / 100.0);
  }
  return std::min(1.0, speed_limit_ / dodge_.speed);
}

// 판정 이력은 남긴다(RL 판과 같다). 이번 일만 끝낸다
void ClosingGuardShim::reset()
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    endEpisode(clock_->now(), "reset");
    // controller_server는 goal이 끝날 때마다 모든 controller의 reset()을 부른다(publishZeroVelocity). 다음 goal의 첫
    // 계산 주기에 지금 상태를 한 번 내서, 그 goal 내내 막기가 안 걸려도 상태 글이 남게 한다
    announce_ = true;
  }
  inner_->reset();
}

void ClosingGuardShim::setPlan(const nav_msgs::msg::Path & path)
{
  inner_->setPlan(path);
}

void ClosingGuardShim::onScan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  scan_ = std::move(scan);
}

// ---- 라이다를 판정에 넣기 ----
bool ClosingGuardShim::lidarPose(const std::string & frame)
{
  if (have_lidar_ && frame == lidar_frame_) {
    return true;
  }
  try {
    const auto t = tf_->lookupTransform(base_frame_, frame, tf2::TimePointZero);
    lidar_x_ = t.transform.translation.x;
    lidar_y_ = t.transform.translation.y;
    lidar_yaw_ = tf2::getYaw(t.transform.rotation);
    lidar_frame_ = frame;
    have_lidar_ = true;
    RCLCPP_INFO(
      logger_, "closing guard: %s lidar %s at (%.3f, %.3f) yaw %.3f rad in %s",
      plugin_name_.c_str(), frame.c_str(), lidar_x_, lidar_y_, lidar_yaw_, base_frame_.c_str());
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

void ClosingGuardShim::feedGuard(const rclcpp::Time & now)
{
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan = scan_;
  }
  if (!scan || !lidarPose(scan->header.frame_id)) {
    return;
  }
  const rclcpp::Time stamp(scan->header.stamp, now.get_clock_type());
  if (!have_stamp_ || stamp != stamp_) {
    // 자세를 못 찾은 스캔은 다음 주기에 다시 넣어 보고, 그 전에 새 스캔이 오면 버리고 센다
    tf_misses_ += pending_ ? 1 : 0;
    stamp_ = stamp;
    have_stamp_ = true;
    pending_ = true;
    const ScanView view{scan->angle_min, scan->angle_increment, scan->range_min, scan->range_max,
      &scan->ranges};
    rays_ = scan_to_rays(view, lidar_yaw_, guard_.params().unknown_no_return);
  }
  if (!pending_) {
    return;
  }
  geometry_msgs::msg::TransformStamped t;
  try {
    t = tf_->lookupTransform(global_frame_, scan->header.frame_id, tf2_ros::fromMsg(scan->header.stamp));
  } catch (const tf2::TransformException &) {
    return;
  }
  const double yaw = tf2::getYaw(t.transform.rotation) - lidar_yaw_;
  // 자세를 찾은 스캔만 비키기에 쓴다(판정에 넣은 스캔과 같아 caught()의 레이 번호와 맞는다)
  scan_lx_ = t.transform.translation.x;
  scan_ly_ = t.transform.translation.y;
  scan_yaw_ = yaw;
  exec_rays_ = rays_;
  exec_stamp_ = stamp;
  have_exec_ = true;
  guard_.add_scan(
    rays_, t.transform.translation.x, t.transform.translation.y, yaw, stamp.seconds(),
    now.seconds());
  pending_ = false;
}

// 스캔 한 레이의 점을 지금 자세의 base 틀로: 스캔 때 라이다 자리(odom)에서 나간 점을 지금 자세로 옮긴다
Pt ClosingGuardShim::movedPoint(size_t k, double r, const Pose2 & here) const
{
  const double a = (-180.0 + static_cast<double>(k)) * (kPi / 180.0);
  const double cs = std::cos(scan_yaw_), ss = std::sin(scan_yaw_);
  const double ox = scan_lx_ + cs * r * std::cos(a) - ss * r * std::sin(a);
  const double oy = scan_ly_ + ss * r * std::cos(a) + cs * r * std::sin(a);
  const double dx = ox - here.x, dy = oy - here.y;
  const double ch = std::cos(here.yaw), sh = std::sin(here.yaw);
  return {ch * dx + sh * dy, -sh * dx + ch * dy};
}

std::vector<Pt> ClosingGuardShim::planPoints(const Pose2 & here)
{
  std::vector<Pt> pts;
  pts.reserve(exec_rays_.size());
  self_mask_.assign(kRays, std::numeric_limits<float>::quiet_NaN());
  for (size_t k = 0; k < exec_rays_.size() && k < self_mask_.size(); ++k) {
    const double r = exec_rays_[k];
    if (!(r < kRayFar - 1e-6)) {
      continue;  // 반환 없음
    }
    // 자기 반환은 몸에 붙어 있으므로 스캔 때 base 틀(라이다에 붙은 틀) 그대로 본다
    const double a = (-180.0 + static_cast<double>(k)) * (kPi / 180.0);
    const Pt raw{lidar_x_ + r * std::cos(a), lidar_y_ + r * std::sin(a)};
    if (polygon_distance(footprint_, raw) <= dodge_.self_m) {
      self_mask_[k] = static_cast<float>(r);
      continue;
    }
    pts.push_back(movedPoint(k, r, here));
  }
  return pts;
}

std::vector<Pt> ClosingGuardShim::execPoints(const Pose2 & here) const
{
  std::vector<Pt> pts;
  pts.reserve(exec_rays_.size());
  for (size_t k = 0; k < exec_rays_.size(); ++k) {
    const double r = exec_rays_[k];
    if (!(r < kRayFar - 1e-6)) {
      continue;
    }
    if (k < self_mask_.size() && std::isfinite(self_mask_[k]) &&
      std::abs(r - self_mask_[k]) <= kSelfMatchM)
    {
      continue;  // 계획 때와 같은 자리의 자기 반환
    }
    pts.push_back(movedPoint(k, r, here));
  }
  return pts;
}

// 자세를 찾은 마지막 스캔의 나이. 자세를 못 찾은 스캔은 비키기에 쓰지 않으므로 그 시각은 셈하지 않는다
double ClosingGuardShim::scanAge(const rclcpp::Time & now) const
{
  return have_exec_ ? (now - exec_stamp_).seconds() : 1e9;
}

std::vector<Pt> ClosingGuardShim::threatPoints(const Pose2 & here) const
{
  std::vector<Pt> pts;
  if (!have_exec_) {
    return pts;
  }
  // 걸린 레이 번호는 걸린 스캔의 것이고 exec_rays_는 가장 새 스캔이다. 그 사이 반환이 없어졌거나(nan, 모름) 먼 값(kRayFar,
  // 모름을 끈 판의 반환 없음)이 된 레이는 위협점으로 쓰지 않는다(nan 점은 위협 중심을 망가뜨린다)
  for (const int k : guard_.caught()) {
    if (k < 0 || static_cast<size_t>(k) >= exec_rays_.size()) {
      continue;
    }
    const double r = exec_rays_[k];
    if (!(r < kRayFar - 1e-6)) {
      continue;
    }
    pts.push_back(movedPoint(static_cast<size_t>(k), r, here));
  }
  return pts;
}

// ---- 한 주기 ----
geometry_msgs::msg::TwistStamped ClosingGuardShim::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  std::unique_lock<std::mutex> lock(state_mutex_);
  const rclcpp::Time now = clock_->now();
  // goal 사이처럼 오래 불리지 않았으면 지난 일은 끝난 것으로 본다
  if (have_last_call_ && ((now - last_call_).seconds() > kPauseS || now < last_call_)) {
    endEpisode(now, "pause");
  }
  have_last_call_ = true;
  last_call_ = now;
  feedGuard(now);
  const bool holding = guard_.holding(now.seconds());
  if (holding) {
    last_hold_ = now;
  }
  const Pose2 here{pose.pose.position.x, pose.pose.position.y, yawOf(pose.pose.orientation)};
  here_x_ = here.x;
  here_y_ = here.y;
  const double v_meas = velocity.linear.x;

  switch (phase_) {
    case Phase::kIdle:
      if (holding) {
        phase_ = Phase::kStop;
        episode_since_ = now;
        stand_since_.reset();
        no_room_logged_ = false;
        unseen_logged_ = false;
        ++stops_;
        ++sum_stops_;
        const auto threat = threatPoints(here);
        double r = 0.0, b = 0.0;
        if (!threat.empty()) {
          double best = 1e9;
          for (const auto & q : threat) {
            const double d = std::hypot(q.x, q.y);
            if (d < best) {
              best = d;
              b = std::atan2(q.y, q.x) * 180.0 / kPi;
            }
          }
          r = best;
        }
        RCLCPP_WARN(
          logger_, "CLOSING_STOP id=%s range=%.3f bearing=%.0f rays=%zu", plugin_name_.c_str(), r,
          b, guard_.caught().size());
      }
      break;
    case Phase::kStop:
      if (!holding) {
        endEpisode(now, "clear");
      } else {
        maybeDodge(now, here, v_meas);
      }
      break;
    case Phase::kWait:
      if ((now - last_hold_).seconds() >= clear_s_) {
        endEpisode(now, "clear");
      } else if (holding) {
        maybeDodge(now, here, v_meas);
      } else {
        stand_since_.reset();
      }
      break;
    case Phase::kDodge:
      break;
  }

  geometry_msgs::msg::TwistStamped cmd;
  Twist2 dodge_cmd{0.0, 0.0};
  if (phase_ == Phase::kDodge && stepDodge(now, here, dodge_cmd)) {
    cmd.header.frame_id = pose.header.frame_id;
    cmd.header.stamp = now;
    cmd.twist.linear.x = dodge_cmd.v;
    cmd.twist.angular.z = dodge_cmd.w;
  } else {
    lock.unlock();
    try {
      cmd = inner_->computeVelocityCommands(pose, velocity, goal_checker);
    } catch (...) {
      std::lock_guard<std::mutex> again(state_mutex_);
      endEpisode(clock_->now(), "inner_failed");
      throw;
    }
    lock.lock();
    // 막는 동안 전진만 0. 회전과 후진은 그대로 둔다
    if ((phase_ == Phase::kStop || phase_ == Phase::kWait || phase_ == Phase::kDodge) &&
      cmd.twist.linear.x > 0.0)
    {
      cmd.twist.linear.x = 0.0;
      ++blocked_cycles_;
      ++sum_blocked_;
    }
  }
  publishState(now, true);
  summary(now);
  return cmd;
}

// ---- 비키기 ----
double bounded_deadline_s(double s)
{
  if (std::isnan(s)) {
    return kMaxDeadlineS;
  }
  return std::clamp(s, -kMaxDeadlineS, kMaxDeadlineS);
}

bool scale_dropped(double f, double ref)
{
  return f < ref * (1.0 - 1e-9);
}

// 아주 낮은 속도 제한(비율 0에 가까움)이면 상한은 kMaxDeadlineS(약 11.6일)로 사실상 없다. 그동안 서 있으면
// 진행 검사 봐주기 상한(closing_guard_excuse_s)이 지나 Nav2가 goal을 끝낸다
double ClosingGuardShim::segDeadline(const Segment & s, double scale) const
{
  const double t = s.v != 0.0 ? s.length / (std::abs(s.v) * scale) :
    (std::abs(s.w) > 1e-9 ? s.length / std::abs(s.w) : 0.0);
  return bounded_deadline_s(2.0 * t + 1.0);
}

void ClosingGuardShim::pushDeadline(const rclcpp::Time & now, double add_s)
{
  const double left = (seg_deadline_ - now).seconds();
  seg_deadline_ = now + rclcpp::Duration::from_seconds(
    bounded_deadline_s(left + bounded_deadline_s(add_s)));
}

void ClosingGuardShim::maybeDodge(const rclcpp::Time & now, const Pose2 & here, double v_meas)
{
  if (mode_ != Mode::kDodge) {
    return;
  }
  if (std::abs(v_meas) >= stand_mps_) {
    stand_since_.reset();
    return;
  }
  if (!stand_since_) {
    stand_since_ = now;
  }
  if ((now - *stand_since_).seconds() < dodge_after_s_) {
    return;
  }
  if (dodges_ >= dodge_max_ || total_m_ >= max_total_m_ - 1e-6) {
    if (!no_room_logged_) {
      ++no_room_;
      ++sum_no_room_;
      no_room_logged_ = true;
      RCLCPP_WARN(
        logger_, "CLOSING_NO_ROOM id=%s why=limit dodges=%d moved=%.2f", plugin_name_.c_str(),
        dodges_, total_m_);
    }
    return;
  }
  if (last_plan_try_.nanoseconds() != 0 && (now - last_plan_try_).seconds() < kRetryS &&
    now >= last_plan_try_)
  {
    return;
  }
  // 낡은 스캔으로는 계획하지 않는다(다음 주기에 다시)
  const double age = scanAge(now);
  if (age > scan_age_max_ || age < -0.05) {
    return;
  }
  last_plan_try_ = now;
  const auto pts = planPoints(here);
  const auto threat = threatPoints(here);
  // 걸린 레이가 가장 새 스캔에서 모두 반환이 없으면 위협이 어디 있는지 모른다. 빈 위협은 plan_dodge가 정면으로 가정하므로
  // 보이지 않는 위협 쪽으로 비킬 수 있다: 비키지 않고 선 채로 다음 스캔에서 다시 잰다(비킬 곳이 없을 때처럼 선다)
  if (threat.empty() && !guard_.caught().empty()) {
    if (!unseen_logged_) {
      unseen_logged_ = true;
      RCLCPP_WARN(
        logger_, "CLOSING_THREAT_UNSEEN id=%s caught=%zu: the caught rays have no return now, standing",
        plugin_name_.c_str(), guard_.caught().size());
    }
    return;
  }
  std::function<bool(const Pose2 &)> pose_ok;
  std::unique_ptr<std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>> costmap_lock;
  nav2_costmap_2d::Costmap2D * costmap = use_costmap_ ? costmap_ros_->getCostmap() : nullptr;
  std::vector<geometry_msgs::msg::Point> fp_msg;
  if (costmap) {
    costmap_lock = std::make_unique<std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>>(
      *costmap->getMutex());
    fp_msg = costmap_ros_->getRobotFootprint();
    const double c = std::cos(here.yaw);
    const double s = std::sin(here.yaw);
    pose_ok = [costmap, fp_msg, here, c, s](const Pose2 & q) {
        nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap);
        const double cost = checker.footprintCostAtPose(
          here.x + c * q.x - s * q.y, here.y + s * q.x + c * q.y, here.yaw + q.yaw, fp_msg);
        return cost < nav2_costmap_2d::LETHAL_OBSTACLE || cost == nav2_costmap_2d::NO_INFORMATION;
      };
  }
  std::vector<Candidate> report;
  const auto plan = plan_dodge(footprint_, pts, threat, dodge_, pose_ok, &report);
  costmap_lock.reset();
  if (plan) {
    double length = 0.0;
    for (const auto & sgm : plan->segs) {
      length += sgm.v != 0.0 ? sgm.length : 0.0;
    }
    // 이번 일에 남은 거리보다 긴 비키기는 시작하지 않는다
    if (total_m_ + length > max_total_m_ + 1e-6) {
      if (!no_room_logged_) {
        ++no_room_;
        ++sum_no_room_;
        no_room_logged_ = true;
        RCLCPP_WARN(
          logger_, "CLOSING_NO_ROOM id=%s why=limit kind=%s m=%.2f moved=%.2f max=%.2f",
          plugin_name_.c_str(), kind_name(plan->kind), length, total_m_, max_total_m_);
      }
      return;
    }
    startDodge(now, here, *plan);
    return;
  }
  if (!no_room_logged_) {
    ++no_room_;
    ++sum_no_room_;
    no_room_logged_ = true;
    std::ostringstream why;
    for (const auto & c : report) {
      why << " " << kind_name(c.kind) << "=" << c.why;
    }
    RCLCPP_WARN(
      logger_, "CLOSING_NO_ROOM id=%s threat_rays=%zu%s", plugin_name_.c_str(), threat.size(),
      why.str().c_str());
  }
}

void ClosingGuardShim::startDodge(const rclcpp::Time & now, const Pose2 & here, const DodgePlan & plan)
{
  phase_ = Phase::kDodge;
  plan_ = plan;
  seg_i_ = 0;
  seg_done_ = 0.0;
  prev_ = here;
  dodge_from_ = here;
  extended_ = false;
  deadline_scale_ = speedScale();
  seg_deadline_ = now + rclcpp::Duration::from_seconds(segDeadline(plan_.segs[0], deadline_scale_));
  stand_since_.reset();
  no_room_logged_ = false;
  unseen_logged_ = false;
  ++dodges_;
  ++dodges_total_;
  ++sum_dodges_;
  last_kind_ = plan.kind;
  double length = 0.0;
  for (const auto & s : plan.segs) {
    length += s.v != 0.0 ? s.length : 0.0;
  }
  RCLCPP_WARN(
    logger_, "CLOSING_DODGE id=%s kind=%s m=%.2f to=(%.2f, %.2f) score=%.3f n=%d",
    plugin_name_.c_str(), kind_name(plan.kind), length, plan.end.x, plan.end.y, plan.score, dodges_);
}

void ClosingGuardShim::abortDodge(const rclcpp::Time & now, const std::string & why)
{
  ++aborts_;
  ++sum_aborts_;
  RCLCPP_WARN(
    logger_, "CLOSING_DODGE_ABORT id=%s why=%s moved=%.2f", plugin_name_.c_str(), why.c_str(),
    std::hypot(prev_.x - dodge_from_.x, prev_.y - dodge_from_.y));
  // 계속 다가오면 선 채로 다시 잰다(비킨 횟수 상한 안에서), 아니면 비기를 기다린다
  phase_ = guard_.holding(now.seconds()) ? Phase::kStop : Phase::kWait;
  stand_since_.reset();
}

// 비키는 명령을 cmd에 넣고 참을 돌려준다. 끝났거나 멈췄으면 거짓(이번 주기는 안쪽 명령을 막아 쓴다)
bool ClosingGuardShim::stepDodge(const rclcpp::Time & now, const Pose2 & here, Twist2 & cmd)
{
  Segment & seg = plan_.segs[seg_i_];
  if (seg.v != 0.0) {
    const double d = std::hypot(here.x - prev_.x, here.y - prev_.y);
    seg_done_ += d;
    total_m_ += d;
  } else {
    seg_done_ += std::abs(wrap(here.yaw - prev_.yaw));
  }
  prev_ = here;
  if (total_m_ > max_total_m_ + 0.02) {
    abortDodge(now, "limit");
    return false;
  }
  const double age = scanAge(now);
  if (age > scan_age_max_ || age < -0.05) {
    abortDodge(now, "stale_scan");
    return false;
  }
  // 마지막 조각이 직선 · 호이고 아직 다가오면 빈 곳이 있는 동안 조금씩 늘린다(이번 일 합 max_total_m까지)
  const bool last = seg_i_ + 1 == plan_.segs.size();
  const double left = std::max(0.0, seg.length - seg_done_);
  if (last && seg.v != 0.0 && guard_.holding(now.seconds()) && left < kExtendStep &&
    total_m_ + left + kExtendStep <= max_total_m_ + 1e-6)
  {
    seg.length += kExtendStep;
    pushDeadline(now, 2.0 * kExtendStep / (std::abs(seg.v) * deadline_scale_));
    extended_ = true;
  }
  if (seg_done_ >= seg.length - 1e-3) {
    ++seg_i_;
    seg_done_ = 0.0;
    if (seg_i_ >= plan_.segs.size()) {
      phase_ = Phase::kWait;
      stand_since_.reset();
      RCLCPP_WARN(
        logger_, "CLOSING_DODGE_DONE id=%s kind=%s moved=%.2f%s", plugin_name_.c_str(),
        kind_name(plan_.kind), std::hypot(here.x - dodge_from_.x, here.y - dodge_from_.y),
        extended_ ? " extended" : "");
      return false;
    }
    deadline_scale_ = speedScale();
    seg_deadline_ = now + rclcpp::Duration::from_seconds(segDeadline(plan_.segs[seg_i_], deadline_scale_));
  }
  const Segment & go = plan_.segs[seg_i_];
  // 속도 제한은 매 주기 다시 읽어 직선 · 호 조각을 같은 길(같은 곡률)로 느리게 간다.
  // 제한이 낮아지면 남은 길에 맞춰 시간 상한을 늘린다(멈춰 있으면 여전히 시간 초과로 끝난다)
  const double f = go.v != 0.0 ? speedScale() : 1.0;
  if (go.v != 0.0 && scale_dropped(f, deadline_scale_)) {
    const double left_now = std::max(0.0, go.length - seg_done_);
    pushDeadline(now, 2.0 * left_now / std::abs(go.v) * (1.0 / f - 1.0 / deadline_scale_));
    deadline_scale_ = f;
  }
  if (now > seg_deadline_) {
    abortDodge(now, "timeout");
    return false;
  }
  const Twist2 out{go.v * f, go.w * f};
  if (!step_safe(footprint_, execPoints(here), out.v, out.w, 0.4, exec_margin_m_)) {
    abortDodge(now, "blocked");
    return false;
  }
  cmd = out;
  return true;
}

void ClosingGuardShim::endEpisode(const rclcpp::Time & now, const std::string & why)
{
  if (phase_ != Phase::kIdle) {
    RCLCPP_WARN(
      logger_, "CLOSING_GO id=%s why=%s after=%.2fs dodges=%d moved=%.2f", plugin_name_.c_str(),
      why.c_str(), (now - episode_since_).seconds(), dodges_, total_m_);
  }
  phase_ = Phase::kIdle;
  dodges_ = 0;
  total_m_ = 0.0;
  stand_since_.reset();
  no_room_logged_ = false;
  unseen_logged_ = false;
  publishState(now);
}

void ClosingGuardShim::publishState(const rclcpp::Time & now, bool cycle)
{
  const std::string s = phaseName(phase_);
  GuardBoard::instance().mark(key_, phase_ != Phase::kIdle, now.nanoseconds(), here_x_, here_y_);
  const bool announce = cycle && announce_;
  if (cycle) {
    announce_ = false;
  }
  if (!announce && s == "idle" && last_state_ == "idle") {
    return;
  }
  last_state_ = s;
  if (state_pub_ && state_pub_->is_activated()) {
    std_msgs::msg::String m;
    m.data = s;
    state_pub_->publish(m);
  }
}

void ClosingGuardShim::summary(const rclcpp::Time & now)
{
  if (last_summary_.nanoseconds() == 0 || now < last_summary_) {
    last_summary_ = now;
    return;
  }
  if ((now - last_summary_).seconds() < summary_s_) {
    return;
  }
  last_summary_ = now;
  if (sum_stops_ + sum_dodges_ + sum_no_room_ + sum_aborts_ == 0 && sum_blocked_ == 0) {
    return;
  }
  RCLCPP_WARN(
    logger_, "closing guard %s: stops %d, dodges %d, no room %d, aborts %d, forward blocked cycles "
    "%ld, tf misses %d (last %.0f s)", plugin_name_.c_str(), sum_stops_, sum_dodges_, sum_no_room_,
    sum_aborts_, sum_blocked_, tf_misses_, summary_s_);
  sum_stops_ = sum_dodges_ = sum_no_room_ = sum_aborts_ = 0;
  sum_blocked_ = 0;
}

}  // namespace pode_closing_guard

PLUGINLIB_EXPORT_CLASS(pode_closing_guard::ClosingGuardShim, nav2_core::Controller)
