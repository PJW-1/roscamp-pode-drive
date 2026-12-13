// GoalRelaxPlanner: 다른 global planner를 품고, 방향이 필요 없는 목표는 도착 방향을 풀어 준다.
// Jazzy SmacPlannerLattice는 언제나 목표 방향 칸으로 들어가므로(goal_heading_mode 없음) S자 길이 생긴다.
// controller가 목표마다 끝에서 제자리로 돌아 최종 yaw를 맞추므로, 길을 짤 때만 목표 방향을
// 출발점에서 목표를 보는 방향(bearing)으로 바꾸고, 길의 마지막 점은 원래 목표 yaw로 되돌린다.
//
// 파라미터(<name>.):
//   inner_plugin         string   필수. 품을 planner(예: nav2_smac_planner::SmacPlannerLattice).
//                                 같은 <name>으로 configure하므로 자기 파라미터를 그대로 읽는다.
//   relax_heading        bool     기본 false: 출발점 · 목표를 그대로 넘긴다.
//   keep_heading_points  double[] 기본 []: [x1, y1, x2, y2, ...]. 이 점에서
//   keep_heading_radius  double   기본 0.05 m 안의 목표는 yaw를 그대로 둔다.
#ifndef PODE_GOAL_RELAX__GOAL_RELAX_PLANNER_HPP_
#define PODE_GOAL_RELAX__GOAL_RELAX_PLANNER_HPP_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace pode_goal_relax
{

class GoalRelaxPlanner : public nav2_core::GlobalPlanner
{
public:
  GoalRelaxPlanner();
  ~GoalRelaxPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

protected:
  // 목표가 keep_heading_points 가운데 하나에서 keep_heading_radius 안인가
  bool keepsHeading(const geometry_msgs::msg::PoseStamped & goal) const;

  std::string name_;
  rclcpp::Logger logger_{rclcpp::get_logger("GoalRelaxPlanner")};
  rclcpp::Clock::SharedPtr clock_;
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader_;
  nav2_core::GlobalPlanner::Ptr inner_;

  bool relax_heading_{false};
  std::vector<double> keep_points_;  // [x1, y1, x2, y2, ...]
  double keep_radius_{0.05};

  bool frame_warned_{false};
  bool logged_any_{false};
  geometry_msgs::msg::PoseStamped last_logged_goal_;
  rclcpp::Time last_log_time_;
};

}  // namespace pode_goal_relax

#endif  // PODE_GOAL_RELAX__GOAL_RELAX_PLANNER_HPP_
