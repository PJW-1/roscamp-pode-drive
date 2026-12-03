// DelayCompShim: 안쪽 controller에 반응 지연만큼 앞당긴 자세 · 속도를 넘긴다
#ifndef PODE_DELAY_COMP__DELAY_COMP_SHIM_HPP_
#define PODE_DELAY_COMP__DELAY_COMP_SHIM_HPP_

#include <chrono>
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pluginlib/class_loader.hpp"
#include "pode_delay_comp/delay_predictor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

namespace pode_delay_comp
{

class DelayCompShim : public nav2_core::Controller
{
public:
  using Clock = std::chrono::steady_clock;

  DelayCompShim();
  ~DelayCompShim() override = default;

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
  // 감쌀 controller를 만든다(시험에서 가짜로 바꿔 끼운다)
  virtual nav2_core::Controller::Ptr createInner(const std::string & type);
  // 노드 시계, 초(시험에서 고정값으로 바꾼다)
  virtual double nowSec();
  // 보낸 명령 하나를 받은 시각으로 기록한다
  void onCmd(double v, double w);
  // 요약 줄을 summary_level 수준으로 남긴다
  void logSummary(const std::string & line);

  std::string plugin_name_;
  rclcpp::Logger logger_{rclcpp::get_logger("DelayCompShim")};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Clock steady_ros_clock_{RCL_STEADY_TIME};  // 경고 간격용
  pluginlib::ClassLoader<nav2_core::Controller> loader_;
  nav2_core::Controller::Ptr inner_;
  bool enabled_{false};
  bool summary_warn_{false};

  // 명령 기록(구독 콜백과 계산 스레드가 달라 잠근다)
  std::mutex hist_mutex_;
  DelayPredictor predictor_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr pred_pub_;

  // 요약 줄 통계
  std::mutex stats_mutex_;
  std::size_t calls_{0};
  std::size_t predicted_{0};
  std::size_t unknown_{0};
  std::size_t stamp_bad_{0};
  std::size_t predict_runs_{0};
  double horizon_s_sum_{0.0};
  double dyaw_abs_sum_{0.0};
  double predict_us_sum_{0.0};
  double predict_us_max_{0.0};
  std::size_t predict_over_500us_{0};
  std::string last_summary_line_;
};

}  // namespace pode_delay_comp

#endif  // PODE_DELAY_COMP__DELAY_COMP_SHIM_HPP_
