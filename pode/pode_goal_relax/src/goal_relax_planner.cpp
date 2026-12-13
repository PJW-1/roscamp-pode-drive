#include "pode_goal_relax/goal_relax_planner.hpp"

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
  const std::string inner_type = node->get_parameter(name + ".inner_plugin").as_string();
  inner_ = loader_.createSharedInstance(inner_type);
  inner_->configure(parent, name, tf, costmap_ros);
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

bool GoalRelaxPlanner::keepsHeading(const geometry_msgs::msg::PoseStamped &) const
{
  return true;
}

// 빈 껍데기(시험이 먼저 실패하는지 보기 위함): 그대로 넘긴다
nav_msgs::msg::Path GoalRelaxPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  return inner_->createPlan(start, goal, cancel_checker);
}

}  // namespace pode_goal_relax

PLUGINLIB_EXPORT_CLASS(pode_goal_relax::GoalRelaxPlanner, nav2_core::GlobalPlanner)
