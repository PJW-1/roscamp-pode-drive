// TouchBackUp: Nav2 BackUp과 같은 곧은 후진(odom 틀)이고 충돌 검사만 touch.hpp로 바꾼 것. 관제 에이전트의 곧은 후진에만 쓴다.
#ifndef PODE_TOUCH_GUARD__TOUCH_BACK_UP_HPP_
#define PODE_TOUCH_GUARD__TOUCH_BACK_UP_HPP_

#include <memory>
#include <string>

#include "nav2_behaviors/plugins/drive_on_heading.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_msgs/action/back_up.hpp"
#include "pode_touch_guard/touch.hpp"

namespace pode_touch_guard
{

class TouchBackUp : public nav2_behaviors::DriveOnHeading<nav2_msgs::action::BackUp>
{
public:
  using Goal = nav2_msgs::action::BackUp::Goal;

  void onConfigure() override;
  void onCleanup() override;
  nav2_behaviors::ResultStatus onRun(const std::shared_ptr<const Goal> command) override;
  nav2_behaviors::ResultStatus onCycleUpdate() override;

protected:
  // 지금 자리에서 남은 만큼 곧게 물러나면 걸리는 까닭. 가도 되면 빈 글
  std::string trouble(const geometry_msgs::msg::PoseStamped & pose, double left_m);

  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_;
  std::unique_ptr<Touch> touch_;
  double look_s_{2.0};
  double patience_s_{1.0};
  bool waiting_{false};
  rclcpp::Time since_{0, 0, RCL_ROS_TIME};
};

}  // namespace pode_touch_guard

#endif  // PODE_TOUCH_GUARD__TOUCH_BACK_UP_HPP_
