// GuardProgressChecker: 다른 progress checker를 품고, ClosingGuardShim이 막거나 비키는 동안은 정체로 보지 않는다
#pragma once

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/progress_checker.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace pode_closing_guard
{

class GuardProgressChecker : public nav2_core::ProgressChecker
{
public:
  GuardProgressChecker();
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;
  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;
  void reset() override;

  // 시험용: 봐준 횟수와 상한을 넘어 봐주지 않은 횟수
  int excusedCount() const {return excused_;}
  int cappedCount() const {return capped_;}

protected:
  virtual nav2_core::ProgressChecker::Ptr createInner(const std::string & type);

  pluginlib::ClassLoader<nav2_core::ProgressChecker> loader_;
  nav2_core::ProgressChecker::Ptr inner_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("GuardProgressChecker")};
  std::string key_;
  std::string name_;
  double grace_s_{1.0};
  double cap_s_{20.0};
  bool was_excused_{false};
  bool was_capped_{false};
  int excused_{0};
  int capped_{0};
};

}  // namespace pode_closing_guard
