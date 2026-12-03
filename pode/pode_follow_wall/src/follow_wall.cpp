#include "pode_follow_wall/follow_wall.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace pode_follow_wall
{

using nav2_util::declare_parameter_if_not_declared;
using rclcpp::ParameterValue;

FollowWall::FollowWall()
: loader_("nav2_core", "nav2_core::Controller")
{
}

// ---- 수명 주기 ----

void FollowWall::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("FollowWall: unable to lock node");
  }
  node_ = parent;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  // 파라미터 선언과 읽기
  auto declare = [&](const std::string & key, const ParameterValue & value) {
      declare_parameter_if_not_declared(node, name + "." + key, value);
    };
  declare("primary_controller",
    ParameterValue(std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")));
  declare("primary_namespace", ParameterValue(std::string("rpp")));
  declare("scan_topic", ParameterValue(std::string("scan")));
  declare("map_topic", ParameterValue(std::string("map_fine")));
  declare("target_gap", ParameterValue(0.03));
  declare("max_correction", ParameterValue(0.02));
  declare("deadband", ParameterValue(0.005));
  declare("filter_alpha", ParameterValue(0.1));
  declare("window_min_angle", ParameterValue(1.0472));
  declare("window_max_angle", ParameterValue(2.0944));
  declare("window_range", ParameterValue(0.30));
  declare("ransac_iterations", ParameterValue(40));
  declare("ransac_threshold", ParameterValue(0.01));
  declare("min_points", ParameterValue(8));
  declare("max_fit_rms", ParameterValue(0.008));
  declare("max_angle_diff", ParameterValue(0.15));
  declare("max_error", ParameterValue(0.06));
  declare("occupied_threshold", ParameterValue(65));
  declare("outer_wall_only", ParameterValue(true));
  declare("max_expected_dist", ParameterValue(0.15));
  declare("shift_full_length", ParameterValue(0.30));
  declare("shift_taper_length", ParameterValue(0.20));
  declare("scan_timeout", ParameterValue(0.3));
  declare("front_wall", ParameterValue(false));
  declare("front_half_angle", ParameterValue(0.2618));
  declare("front_range", ParameterValue(0.40));
  declare("front_hold", ParameterValue(0.5));

  auto get_d = [&](const std::string & key) {return node->get_parameter(name + "." + key).as_double();};
  auto get_i = [&](const std::string & key) {
      return static_cast<int>(node->get_parameter(name + "." + key).as_int());
    };
  auto get_s = [&](const std::string & key) {return node->get_parameter(name + "." + key).as_string();};

  target_gap_ = get_d("target_gap");
  max_correction_ = get_d("max_correction");
  deadband_ = get_d("deadband");
  filter_alpha_ = get_d("filter_alpha");
  wall_params_.window.min_angle = get_d("window_min_angle");
  wall_params_.window.max_angle = get_d("window_max_angle");
  wall_params_.window.range = get_d("window_range");
  wall_params_.fit.ransac_iterations = get_i("ransac_iterations");
  wall_params_.fit.ransac_threshold = get_d("ransac_threshold");
  wall_params_.fit.min_points = get_i("min_points");
  wall_params_.fit.max_rms = get_d("max_fit_rms");
  wall_params_.max_angle_diff = get_d("max_angle_diff");
  wall_params_.max_error = get_d("max_error");
  wall_params_.occupied_threshold = get_i("occupied_threshold");
  wall_params_.outer_only = node->get_parameter(name + ".outer_wall_only").as_bool();
  wall_params_.max_expected_dist = get_d("max_expected_dist");
  shift_full_length_ = get_d("shift_full_length");
  shift_taper_length_ = get_d("shift_taper_length");
  scan_timeout_ = get_d("scan_timeout");
  front_wall_ = node->get_parameter(name + ".front_wall").as_bool();
  front_half_angle_ = get_d("front_half_angle");
  front_range_ = get_d("front_range");
  front_hold_ = get_d("front_hold");

  // 보정 상한은 목표 틈보다 1 cm 이상 작게
  const double cap = std::max(0.0, target_gap_ - 0.01);
  if (max_correction_ > cap + 1e-9) {
    RCLCPP_WARN(logger_, "%s: max_correction %.3f > target_gap - 0.01, using %.3f",
      name.c_str(), max_correction_, cap);
    max_correction_ = cap;
  }

  // 품은 controller를 띄운다(파라미터는 name.primary_namespace 아래)
  const std::string primary_type = get_s("primary_controller");
  const std::string primary_name = name + "." + get_s("primary_namespace");
  primary_ = loader_.createSharedInstance(primary_type);
  primary_->configure(parent, primary_name, tf, costmap_ros);
  // 가까운 점 찾기 범위와 자세 변환 허용 시간은 품은 RPP와 같게(RPP처럼 음수 범위면 끝까지)
  robot_search_dist_ = std::numeric_limits<double>::max();
  if (node->has_parameter(primary_name + ".max_robot_pose_search_dist")) {
    const double d = node->get_parameter(primary_name + ".max_robot_pose_search_dist").as_double();
    if (d >= 0.0) {
      robot_search_dist_ = d;
    }
  }
  if (node->has_parameter(primary_name + ".transform_tolerance")) {
    transform_tolerance_ = node->get_parameter(primary_name + ".transform_tolerance").as_double();
  }

  // 입력과 진단 토픽
  scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    get_s("scan_topic"), rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {scanCallback(msg);});
  map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    get_s("map_topic"), rclcpp::QoS(1).transient_local().reliable(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {mapCallback(msg);});
  state_pub_ = node->create_publisher<msg::FollowWallState>(name + "/state", 10);
  if (front_wall_) {
    front_state_pub_ = node->create_publisher<msg::FollowWallState>(name + "/front_state", 10);
  }

  RCLCPP_INFO(logger_, "%s: wrapping %s as %s (gap %.3f, max correction %.3f)",
    name.c_str(), primary_type.c_str(), primary_name.c_str(), target_gap_, max_correction_);
}

void FollowWall::cleanup()
{
  if (primary_) {
    primary_->cleanup();
  }
  primary_.reset();
  scan_sub_.reset();
  map_sub_.reset();
  state_pub_.reset();
  front_state_pub_.reset();
}

void FollowWall::activate()
{
  primary_->activate();
  state_pub_->on_activate();
  if (front_state_pub_) {
    front_state_pub_->on_activate();
  }
}

void FollowWall::deactivate()
{
  primary_->deactivate();
  state_pub_->on_deactivate();
  if (front_state_pub_) {
    front_state_pub_->on_deactivate();
  }
}

// ---- 입력 ----

void FollowWall::scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  scan_ = msg;
}

void FollowWall::mapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  map_ = msg;
}

// ---- 경로와 명령 ----

void FollowWall::setPlan(const nav_msgs::msg::Path & path)
{
  // 원래 경로를 그대로 넘기고, 옮긴 경로는 주기마다 다시 만든다
  plan_ = path;
  rpp_start_ = 0;
  shifted_ = false;
  front_active_ = false;
  primary_->setPlan(path);
}

double FollowWall::updateCorrection(
  const geometry_msgs::msg::PoseStamped & pose, msg::FollowWallState & state,
  msg::FollowWallState & front_state, double speed, double & offset_x, double & offset_y,
  std::size_t & start, std::size_t & nearest)
{
  offset_x = 0.0;
  offset_y = 0.0;
  // 옆 벽을 보정하지 않을 때는 거른 값을 비운다
  auto no_side = [&]() {
      filtered_error_ = 0.0;
      filter_side_ = 0;
      side_normal_known_ = false;
    };
  // 입력이 없어 아무것도 보정하지 않을 때는 앞 벽 값도 버린다
  auto none = [&]() {
      no_side();
      front_active_ = false;
      return 0.0;
    };
  start = rpp_start_;
  nearest = rpp_start_;
  if (plan_.poses.empty()) {
    return none();
  }

  // 추정 자세(AMCL, 경로 틀): RPP PathHandler::transformPose와 같은 방법으로 변환한다
  geometry_msgs::msg::PoseStamped map_pose = pose;
  if (pose.header.frame_id != plan_.header.frame_id) {
    try {
      tf_->transform(pose, map_pose, plan_.header.frame_id,
        tf2::durationFromSec(transform_tolerance_));
    } catch (const tf2::TransformException & ex) {
      // 품은 RPP를 부르지 않고 RPP와 같은 예외를 낸다(RPP 경로 상태가 앞서 나가지 않게)
      none();
      throw nav2_core::ControllerTFError(
              std::string("Unable to transform robot pose into global plan's frame: ") + ex.what());
    }
  }
  // 따로 띄운 RPP라면 이번 주기에 고를 점과 잘라 낸 뒤의 시작(옮기지 않은 경로 기준)
  nearest = rppClosestIndex(
    plan_, rpp_start_, map_pose.pose.position.x, map_pose.pose.position.y, robot_search_dist_);
  rpp_start_ = nearest;

  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    scan = scan_;
    map = map_;
  }
  if (!scan || !map) {
    return none();
  }
  if (map->header.frame_id != plan_.header.frame_id) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "%s: map frame %s != plan frame %s",
      plugin_name_.c_str(), map->header.frame_id.c_str(), plan_.header.frame_id.c_str());
    return none();
  }
  const double age =
    (clock_->now() - rclcpp::Time(scan->header.stamp, clock_->get_clock_type())).seconds();
  if (age > scan_timeout_) {
    return none();
  }

  // scan을 몸 기준 점으로 바꾼다(라이다 장착 각도를 가정하지 않는다)
  geometry_msgs::msg::TransformStamped tf_base_scan;
  try {
    tf_base_scan = tf_->lookupTransform(
      costmap_ros_->getBaseFrameID(), scan->header.frame_id, tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "%s: %s", plugin_name_.c_str(), ex.what());
    return none();
  }
  const double tx = tf_base_scan.transform.translation.x;
  const double ty = tf_base_scan.transform.translation.y;
  const double tyaw = tf2::getYaw(tf_base_scan.transform.rotation);
  std::vector<Point2> points;
  points.reserve(scan->ranges.size());
  for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
    const double r = scan->ranges[i];
    if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
      continue;
    }
    const double a = scan->angle_min + static_cast<double>(i) * scan->angle_increment + tyaw;
    points.push_back({tx + r * std::cos(a), ty + r * std::sin(a)});
  }

  // 벽 오차
  const double yaw = tf2::getYaw(map_pose.pose.orientation);
  const Pose2 p{map_pose.pose.position.x, map_pose.pose.position.y, yaw};
  const WallMeasurement m = measureWall(points, *map, p, wall_params_);
  state.wall_seen = m.valid;
  state.side = static_cast<int8_t>(m.side);
  state.measured_dist = m.measured.dist;
  state.expected_dist = m.expected.dist;
  state.error = m.error;
  state.line_start.x = m.measured.start.x;
  state.line_start.y = m.measured.start.y;
  state.line_end.x = m.measured.end.x;
  state.line_end.y = m.measured.end.y;
  state.fit_points = m.measured.inliers;
  state.fit_rms = m.measured.rms;
  state.angle_diff = m.angle_diff;

  // 같은 벽인지: 법선이 30도 안으로 같은 쪽
  const double same_wall = std::cos(M_PI / 6.0);

  // 옆 벽: 거르기, 데드밴드, 상한
  double shift = 0.0;
  double normal_x = 0.0, normal_y = 0.0;
  if (!m.valid) {
    no_side();
  } else {
    normal_x = std::cos(yaw) * m.measured.nx - std::sin(yaw) * m.measured.ny;
    normal_y = std::sin(yaw) * m.measured.nx + std::cos(yaw) * m.measured.ny;
    bool restart = m.side != filter_side_;
    // 같은 옆 창에 다른 벽이 들어온 것도 새 벽으로 본다(앞 벽 보정을 켰을 때만)
    if (front_wall_ && side_normal_known_ && side_nx_ * normal_x + side_ny_ * normal_y < same_wall) {
      restart = true;
    }
    if (restart) {
      filtered_error_ = 0.0;
      filter_side_ = m.side;
      // 앞에서 재던 벽이 옆 벽이 됐으면 그 값에서 이어 간다
      if (front_active_ && front_nx_ * normal_x + front_ny_ * normal_y >= same_wall) {
        filtered_error_ = front_filtered_;
        front_active_ = false;
      }
    }
    side_nx_ = normal_x;
    side_ny_ = normal_y;
    side_normal_known_ = true;
    filtered_error_ += filter_alpha_ * (m.error - filtered_error_);
    state.filtered_error = filtered_error_;
    shift = shapeCorrection(filtered_error_, deadband_, max_correction_);
    offset_x = shift * normal_x;
    offset_y = shift * normal_y;
  }

  // 앞 벽(기본 끔): 옆 벽을 따라가는 동안에만 시작하고, 안 보이면 front_hold까지만 쥔다.
  // 옆 필터가 보고 있는 벽은 앞 벽으로 다시 재지 않는다
  if (front_wall_) {
    const WallMeasurement f = measureFront(points, *map, p, wall_params_, front_half_angle_, front_range_);
    const rclcpp::Time now = clock_->now();
    front_state.wall_seen = f.valid;
    front_state.measured_dist = f.measured.dist;
    front_state.expected_dist = f.expected.dist;
    front_state.error = f.error;
    front_state.line_start.x = f.measured.start.x;
    front_state.line_start.y = f.measured.start.y;
    front_state.line_end.x = f.measured.end.x;
    front_state.line_end.y = f.measured.end.y;
    front_state.fit_points = f.measured.inliers;
    front_state.fit_rms = f.measured.rms;
    front_state.angle_diff = f.angle_diff;
    const double fnx = std::cos(yaw) * f.measured.nx - std::sin(yaw) * f.measured.ny;
    const double fny = std::sin(yaw) * f.measured.nx + std::cos(yaw) * f.measured.ny;
    const bool side_has_it = m.valid && f.valid && fnx * normal_x + fny * normal_y >= same_wall;
    if (f.valid && !side_has_it) {
      if (front_active_ && front_nx_ * fnx + front_ny_ * fny < same_wall) {
        front_active_ = false;
      }
      if (!front_active_ && m.valid) {
        front_active_ = true;
        front_filtered_ = 0.0;
      }
      if (front_active_) {
        // scan이 찍힌 뒤 자세 시각까지 벽 쪽으로 나아간 거리는 오차가 아니다
        rclcpp::Time pose_time(pose.header.stamp, clock_->get_clock_type());
        if (pose_time.nanoseconds() == 0) {
          pose_time = now;
        }
        const double lag = std::clamp(
          (pose_time - rclcpp::Time(scan->header.stamp, clock_->get_clock_type())).seconds(),
          0.0, scan_timeout_);
        const double error = f.error - speed * f.measured.nx * lag;
        front_filtered_ += filter_alpha_ * (error - front_filtered_);
        front_nx_ = fnx;
        front_ny_ = fny;
        front_seen_ = now;
      }
    } else if (front_active_) {
      const bool side_took_it = m.valid && front_nx_ * normal_x + front_ny_ * normal_y >= same_wall;
      if (side_took_it || (now - front_seen_).seconds() > front_hold_) {
        front_active_ = false;
      }
    }
  }
  if (front_active_) {
    const double front_shift = shapeCorrection(front_filtered_, deadband_, max_correction_);
    front_state.filtered_error = front_filtered_;
    front_state.applied_shift = front_shift;
    offset_x += front_shift * front_nx_;
    offset_y += front_shift * front_ny_;
    // 두 벽이 직각이 아니어도 어느 벽 쪽으로든 상한을 넘겨 옮기지 않는다
    for (const auto & n : {std::pair<double, double>{normal_x, normal_y},
        std::pair<double, double>{front_nx_, front_ny_}})
    {
      const double along = std::abs(offset_x * n.first + offset_y * n.second);
      if (along > max_correction_) {
        offset_x *= max_correction_ / along;
        offset_y *= max_correction_ / along;
      }
    }
  }
  return shift;
}

geometry_msgs::msg::TwistStamped FollowWall::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  msg::FollowWallState state;
  state.header.stamp = clock_->now();
  state.header.frame_id = costmap_ros_->getBaseFrameID();
  msg::FollowWallState front_state;
  front_state.header = state.header;
  double ox = 0.0, oy = 0.0;
  std::size_t start = 0, nearest = 0;
  const double shift = updateCorrection(
    pose, state, front_state, velocity.linear.x, ox, oy, start, nearest);

  // 보정이 있으면 옮긴 경로를, 보정이 끝나면 원래 경로를 RPP가 쥐고 있었을 시작부터 넘긴다
  if (shift != 0.0 || front_state.applied_shift != 0.0) {
    primary_->setPlan(shiftPath(
        plan_, start, nearest, ox, oy, shift_full_length_, shift_taper_length_));
    shifted_ = true;
  } else if (shifted_) {
    primary_->setPlan(shiftPath(plan_, start, nearest, 0.0, 0.0, 0.0, 0.0));
    shifted_ = false;
  }
  state.applied_shift = shift;
  if (state_pub_ && state_pub_->is_activated()) {
    state_pub_->publish(state);
  }
  if (front_state_pub_ && front_state_pub_->is_activated()) {
    front_state_pub_->publish(front_state);
  }
  return primary_->computeVelocityCommands(pose, velocity, goal_checker);
}

bool FollowWall::cancel()
{
  return primary_->cancel();
}

void FollowWall::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  primary_->setSpeedLimit(speed_limit, percentage);
}

void FollowWall::reset()
{
  filtered_error_ = 0.0;
  filter_side_ = 0;
  side_normal_known_ = false;
  front_active_ = false;
  primary_->reset();
}

}  // namespace pode_follow_wall

PLUGINLIB_EXPORT_CLASS(pode_follow_wall::FollowWall, nav2_core::Controller)
