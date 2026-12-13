#include "pode_goal_relax/goal_relax_planner.hpp"

#include <cmath>
#include <stdexcept>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pode_goal_relax
{

using nav2_util::declare_parameter_if_not_declared;
using rclcpp::ParameterValue;

GoalRelaxPlanner::GoalRelaxPlanner()
: loader_("nav2_core", "nav2_core::GlobalPlanner")
{
}

void GoalRelaxPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("GoalRelaxPlanner: unable to lock node");
  }
  name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  declare_parameter_if_not_declared(node, name + ".inner_plugin", ParameterValue(std::string("")));
  declare_parameter_if_not_declared(node, name + ".relax_heading", ParameterValue(false));
  declare_parameter_if_not_declared(node, name + ".keep_heading_points",
    ParameterValue(std::vector<double>{}));
  declare_parameter_if_not_declared(node, name + ".keep_heading_radius", ParameterValue(0.05));
  const std::string inner_type = node->get_parameter(name + ".inner_plugin").as_string();
  relax_heading_ = node->get_parameter(name + ".relax_heading").as_bool();
  keep_points_ = node->get_parameter(name + ".keep_heading_points").as_double_array();
  keep_radius_ = node->get_parameter(name + ".keep_heading_radius").as_double();
  if (inner_type.empty()) {
    throw std::runtime_error("GoalRelaxPlanner " + name + ": parameter inner_plugin is required");
  }
  if (inner_type == "pode_goal_relax::GoalRelaxPlanner") {
    throw std::runtime_error("GoalRelaxPlanner " + name + ": inner_plugin must not be GoalRelaxPlanner");
  }
  if (keep_points_.size() % 2 != 0) {
    throw std::runtime_error("GoalRelaxPlanner " + name +
            ": keep_heading_points must be [x1, y1, x2, y2, ...]");
  }

  // 품은 planner는 같은 이름으로: 그 파라미터를 그대로 읽는다
  inner_ = loader_.createSharedInstance(inner_type);
  inner_->configure(parent, name, tf, costmap_ros);
  frame_warned_ = false;
  logged_any_ = false;

  RCLCPP_INFO(logger_, "%s: wrapping %s (relax_heading %s, %zu keep points, radius %.3f m)",
    name.c_str(), inner_type.c_str(), relax_heading_ ? "true" : "false", keep_points_.size() / 2,
    keep_radius_);
}

void GoalRelaxPlanner::cleanup()
{
  if (inner_) {
    inner_->cleanup();
  }
  inner_.reset();
}

void GoalRelaxPlanner::activate()
{
  inner_->activate();
}

void GoalRelaxPlanner::deactivate()
{
  inner_->deactivate();
}

bool GoalRelaxPlanner::keepsHeading(const geometry_msgs::msg::PoseStamped & goal) const
{
  for (std::size_t i = 0; i + 1 < keep_points_.size(); i += 2) {
    if (std::hypot(goal.pose.position.x - keep_points_[i],
      goal.pose.position.y - keep_points_[i + 1]) <= keep_radius_)
    {
      return true;
    }
  }
  return false;
}

nav_msgs::msg::Path GoalRelaxPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  if (!relax_heading_ || keepsHeading(goal)) {
    return inner_->createPlan(start, goal, cancel_checker);
  }
  if (start.header.frame_id != goal.header.frame_id) {
    if (!frame_warned_) {
      RCLCPP_WARN(logger_, "%s: start frame '%s' != goal frame '%s', not relaxing the goal heading",
        name_.c_str(), start.header.frame_id.c_str(), goal.header.frame_id.c_str());
      frame_warned_ = true;
    }
    return inner_->createPlan(start, goal, cancel_checker);
  }
  const double dx = goal.pose.position.x - start.pose.position.x;
  const double dy = goal.pose.position.y - start.pose.position.y;
  if (std::hypot(dx, dy) < 1e-6) {
    // 출발점 = 목표: bearing이 없으므로 원래 방향 그대로
    return inner_->createPlan(start, goal, cancel_checker);
  }

  const double bearing = std::atan2(dy, dx);
  geometry_msgs::msg::PoseStamped relaxed = goal;
  relaxed.pose.orientation.x = 0.0;
  relaxed.pose.orientation.y = 0.0;
  relaxed.pose.orientation.z = std::sin(bearing / 2.0);
  relaxed.pose.orientation.w = std::cos(bearing / 2.0);

  // 같은 목표로 다시 짜는 동안은 한 번만, 목표가 빠르게 바뀌어도 1 초에 한 번까지.
  // 1 초 안이라 못 적은 목표는 last_logged_goal_로 삼지 않는다: 그 목표로 다시 짤 때 1 초가 지났으면 적는다
  const rclcpp::Time now = clock_->now();
  if ((!logged_any_ || last_logged_goal_.pose != goal.pose) &&
    (!logged_any_ || (now - last_log_time_).seconds() >= 1.0))
  {
    RCLCPP_INFO(logger_,
      "%s: relaxing goal heading at (%.3f, %.3f): planning into bearing %.3f rad, "
      "path end keeps the goal orientation", name_.c_str(), goal.pose.position.x,
      goal.pose.position.y, bearing);
    last_logged_goal_ = goal;
    last_log_time_ = now;
    logged_any_ = true;
  }

  nav_msgs::msg::Path path = inner_->createPlan(start, relaxed, cancel_checker);
  if (!path.poses.empty()) {
    // controller가 끝에서 제자리로 돌 목표 yaw는 원래 값
    path.poses.back().pose.orientation = goal.pose.orientation;
  }
  return path;
}

}  // namespace pode_goal_relax

PLUGINLIB_EXPORT_CLASS(pode_goal_relax::GoalRelaxPlanner, nav2_core::GlobalPlanner)
