// ClosingGuardShim: 다른 controller를 품고, 라이다로 다가오는 것이 보이면 전진만 막는다(stop).
// dodge에서는 멈춘 뒤에도 계속 다가오면 라이다로 빈 곳을 재서 뒤나 옆으로 비키고, 길이 비면 안쪽 controller로 돌아간다.
// 판정은 pode_rl_controller의 ClosingGuard를 옮긴 것(closing_guard.hpp), 비키기 계획은 dodge.hpp
#pragma once

#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "pode_closing_guard/closing_guard.hpp"
#include "pode_closing_guard/dodge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

namespace pode_closing_guard
{

// 비키기 조각 시간 상한(초)의 크기 한도. 아주 낮은 속도 제한에서도 rclcpp::Time에 더할 수 있게 자른다
constexpr double kMaxDeadlineS = 1.0e6;
// s를 [-kMaxDeadlineS, kMaxDeadlineS]로 자른다(nan은 kMaxDeadlineS)
double bounded_deadline_s(double s);
// 속도 비율 f가 ref보다 내려갔는지. 상대로 견주어 아주 작은 비율 사이의 하락도 본다
bool scale_dropped(double f, double ref);

class ClosingGuardShim : public nav2_core::Controller
{
public:
  enum class Mode {kStop, kDodge};
  enum class Phase {kIdle, kStop, kDodge, kWait};

  ClosingGuardShim();
  ~ClosingGuardShim() override = default;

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

  // 라이다 한 장(구독 콜백과 시험이 부른다)
  void onScan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan);

  Phase phase() const {return phase_;}
  static const char * phaseName(Phase phase);
  int stops() const {return stops_;}
  int dodges() const {return dodges_total_;}
  int noRooms() const {return no_room_;}
  int aborts() const {return aborts_;}
  std::optional<DodgeKind> lastKind() const {return last_kind_;}

protected:
  virtual nav2_core::Controller::Ptr createInner(const std::string & type);

  void feedGuard(const rclcpp::Time & now);
  bool lidarPose(const std::string & frame);
  // 계획할 때: 자기 몸 여유 안의 레이를 자기 반환으로 적어 두고(self_mask_) 나머지 점을 base 틀로 준다
  std::vector<Pt> planPoints(const Pose2 & here);
  // 비키는 중: 스캔 뒤 움직인 만큼 옮긴 점. 계획 때 자기 반환으로 적은 레이가 같은 거리일 때만 뺀다
  std::vector<Pt> execPoints(const Pose2 & here) const;
  std::vector<Pt> threatPoints(const Pose2 & here) const;
  Pt movedPoint(size_t k, double r, const Pose2 & here) const;
  double scanAge(const rclcpp::Time & now) const;
  double speedScale() const;
  void maybeDodge(const rclcpp::Time & now, const Pose2 & here, double v_meas);
  bool stepDodge(const rclcpp::Time & now, const Pose2 & here, Twist2 & cmd);
  void startDodge(const rclcpp::Time & now, const Pose2 & here, const DodgePlan & plan);
  void abortDodge(const rclcpp::Time & now, const std::string & why);
  // 지금 조각의 시간 상한을 add_s만큼 늘린다(합은 kMaxDeadlineS 안으로)
  void pushDeadline(const rclcpp::Time & now, double add_s);
  void endEpisode(const rclcpp::Time & now, const std::string & why);
  // cycle: 계산 주기에서 부를 때 참. 알림(announce_)은 계산 주기에서만 낸다
  void publishState(const rclcpp::Time & now, bool cycle = false);
  void summary(const rclcpp::Time & now);
  double segDeadline(const Segment & s, double scale) const;

  std::string plugin_name_;
  std::string key_;
  rclcpp::Logger logger_{rclcpp::get_logger("ClosingGuardShim")};
  rclcpp::Clock::SharedPtr clock_;
  pluginlib::ClassLoader<nav2_core::Controller> loader_;
  nav2_core::Controller::Ptr inner_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::string global_frame_, base_frame_;

  // ---- 설정 ----
  Mode mode_{Mode::kStop};
  ClosingGuard guard_;
  DodgeParams dodge_;
  double dodge_after_s_{1.0};
  double clear_s_{1.0};
  int dodge_max_{3};
  double max_total_m_{0.8};
  double stand_mps_{0.02};
  bool use_costmap_{true};
  double summary_s_{10.0};
  double exec_margin_m_{0.015};
  double scan_age_max_{0.3};
  double speed_limit_{0.0};
  bool speed_percent_{false};
  std::vector<Pt> footprint_;

  // ---- 라이다 ----
  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  std::string lidar_frame_;
  bool have_lidar_{false};
  double lidar_x_{0.0}, lidar_y_{0.0}, lidar_yaw_{0.0};
  bool have_stamp_{false};
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  bool pending_{false};
  std::vector<float> rays_;
  int tf_misses_{0};
  double scan_lx_{0.0}, scan_ly_{0.0}, scan_yaw_{0.0};  // exec_rays_를 찍은 때 라이다 자리와 base 방향(odom)
  std::vector<float> self_mask_;  // 레이마다 자기 반환 거리, 아니면 NaN
  std::vector<float> exec_rays_;  // 자세를 찾은 마지막 스캔(비키기 계획 · 실행은 이것만 쓴다)
  bool have_exec_{false};
  rclcpp::Time exec_stamp_{0, 0, RCL_ROS_TIME};

  // ---- 상태 ----
  std::mutex state_mutex_;
  Phase phase_{Phase::kIdle};
  rclcpp::Time episode_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_hold_{0, 0, RCL_ROS_TIME};
  std::optional<rclcpp::Time> stand_since_;
  rclcpp::Time last_plan_try_{0, 0, RCL_ROS_TIME};
  bool no_room_logged_{false};
  bool unseen_logged_{false};  // 이번 일에 CLOSING_THREAT_UNSEEN을 이미 적었는지
  int dodges_{0};  // 이번 일에서 비킨 횟수
  double total_m_{0.0};  // 이번 일에서 비키며 간 거리
  bool have_last_call_{false};
  rclcpp::Time last_call_{0, 0, RCL_ROS_TIME};

  // ---- 비키는 중 ----
  DodgePlan plan_{};
  size_t seg_i_{0};
  double seg_done_{0.0};
  rclcpp::Time seg_deadline_{0, 0, RCL_ROS_TIME};
  Pose2 prev_{0.0, 0.0, 0.0};
  Pose2 dodge_from_{0.0, 0.0, 0.0};
  bool extended_{false};
  double deadline_scale_{1.0};  // 지금 조각의 시간 상한을 잡을 때 쓴 속도 비율
  std::optional<DodgeKind> last_kind_;

  // ---- 알림 ----
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr state_pub_;
  std::string last_state_{"idle"};
  // 참이면 다음 계산 주기에 지금 상태를 한 번 낸다(activate · reset 뒤). 막기가 안 걸린 goal도 글이 남고, 그 goal에
  // 안 쓰인 감싸개(reset만 받음)는 글을 내지 않는다
  bool announce_{true};
  // 마지막 계산 주기의 로봇 자리(막기 상태판이 풀렸다 다시 걸린 사이에 나아갔는지 잰다)
  double here_x_{std::numeric_limits<double>::quiet_NaN()};
  double here_y_{std::numeric_limits<double>::quiet_NaN()};
  int stops_{0}, dodges_total_{0}, no_room_{0}, aborts_{0};
  long blocked_cycles_{0};
  int sum_stops_{0}, sum_dodges_{0}, sum_no_room_{0}, sum_aborts_{0};
  long sum_blocked_{0};
  rclcpp::Time last_summary_{0, 0, RCL_ROS_TIME};
};

}  // namespace pode_closing_guard
