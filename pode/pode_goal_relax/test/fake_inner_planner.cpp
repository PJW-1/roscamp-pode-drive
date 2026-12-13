// 시험 전용 가짜 planner: 받은 목표를 [start, 받은 목표, 받은 목표] 길로 돌려준다.
// 가운데 점은 GoalRelaxPlanner가 건드리지 않으므로 시험이 받은 목표를 볼 수 있다.
// <name>.fake_empty가 true면 빈 길, <name>.fake_throw가 true면 PlannerException을 던진다.
// 받은 cancel_checker를 부르고, 참이면 길 header.frame_id를 "cancelled"로 바꿔 시험이 전달을 볼 수 있게 한다.
#include <memory>
#include <string>

#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pode_goal_relax_test
{

class FakeInnerPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer>, std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override
  {
    auto node = parent.lock();
    nav2_util::declare_parameter_if_not_declared(node, name + ".fake_empty",
      rclcpp::ParameterValue(false));
    nav2_util::declare_parameter_if_not_declared(node, name + ".fake_throw",
      rclcpp::ParameterValue(false));
    empty_ = node->get_parameter(name + ".fake_empty").as_bool();
    throw_ = node->get_parameter(name + ".fake_throw").as_bool();
  }
  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override
  {
    if (throw_) {
      throw nav2_core::NoValidPathCouldBeFound("fake failure");
    }
    nav_msgs::msg::Path path;
    path.header = goal.header;
    if (!empty_) {
      path.poses = {start, goal, goal};
    }
    if (cancel_checker && cancel_checker()) {
      path.header.frame_id = "cancelled";
    }
    return path;
  }

private:
  bool empty_{false};
  bool throw_{false};
};

}  // namespace pode_goal_relax_test

PLUGINLIB_EXPORT_CLASS(pode_goal_relax_test::FakeInnerPlanner, nav2_core::GlobalPlanner)
