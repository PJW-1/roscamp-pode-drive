// TouchShim: 안쪽 controller(RPP)가 낸 속도로 앞을 내다보아, 이미 겹쳐 보이는 물체에 더 가까워지거나 새 물체에 닿으면
// 서게 한다(touch.hpp). 안쪽의 충돌 검사는 끈 채로 쓴다. 관제 에이전트가 시킨 움직임의 controller에만 붙인다.
#ifndef PODE_TOUCH_GUARD__TOUCH_SHIM_HPP_
#define PODE_TOUCH_GUARD__TOUCH_SHIM_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "pode_touch_guard/touch.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pode_touch_guard
{

class TouchShim : public nav2_core::Controller
{
public:
  TouchShim();
  ~TouchShim() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  bool cancel() override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
  void reset() override;

protected:
  virtual nav2_core::Controller::Ptr createInner(const std::string & type);
  // 로봇에서 길 끝까지 남은 길이. 모르면 아주 큰 값(끊지 않고 끝까지 본다)
  double left(const geometry_msgs::msg::PoseStamped & pose) const;

  std::string plugin_name_;
  rclcpp::Logger logger_{rclcpp::get_logger("TouchShim")};
  pluginlib::ClassLoader<nav2_core::Controller> loader_;
  nav2_core::Controller::Ptr inner_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<Touch> touch_;
  double look_s_{1.0};
  nav_msgs::msg::Path plan_;
};

}  // namespace pode_touch_guard

#endif  // PODE_TOUCH_GUARD__TOUCH_SHIM_HPP_
