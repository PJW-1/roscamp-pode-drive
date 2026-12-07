// PeopleStop: 다른 controller를 품고, 경로 띠 안의 지도에 없는 점(사람) 앞에서 명령을 줄이거나 세운다(TT-73)
// 설계 docs/design_people_stop_2026-12-05.md
#ifndef PODE_PEOPLE_STOP__PEOPLE_STOP_HPP_
#define PODE_PEOPLE_STOP__PEOPLE_STOP_HPP_

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "fleet_interfaces/msg/robot_status_array.hpp"
#include "nav2_core/controller.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "pode_people_stop/people_rule.hpp"
#include "pode_people_stop/vision_gate.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace pode_people_stop
{

class PeopleStop;

// 한 controller_server 안의 PeopleStop들이 같이 쓰는 기다림 신호. 켜져 있는 동안(activate ~ deactivate)
// 5 Hz로 늘 낸다(참이든 거짓이든, RELIABLE · VOLATILE, depth 10). 켜진 PeopleStop(members)마다 기다림을
// 따로 두고 그 OR를 낸다. 각자의 값은 마지막으로 매긴 지 kStaleS 넘으면 거짓으로 친다
struct WaitSignal
{
  static constexpr double kStaleS = 0.5;
  std::mutex mutex;
  std::vector<PeopleStop *> members;  // activate ~ deactivate
  bool current(std::chrono::steady_clock::time_point now) const;
  void leave(PeopleStop * who);
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr pub;
  rclcpp::TimerBase::SharedPtr timer;
  void tick();
};

class PeopleStop : public nav2_core::Controller
{
public:
  PeopleStop();
  ~PeopleStop() override;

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

  // 다른 Pode 자리(나, 팔, 통신 끊김 · 운영 밖 로봇은 뺀다)
  static std::vector<Circle> peerCircles(
    const fleet_interfaces::msg::RobotStatusArray & msg, const std::string & self, double radius);

protected:
  friend struct WaitSignal;
  // 감쌀 controller를 만든다(시험에서 가짜로 바꿔 끼운다)
  virtual nav2_core::Controller::Ptr createInner(const std::string & type);
  // map 틀 (x, y, yaw). stamp가 0이면 최신. 그 시각의 변환이 없으면 false(최신으로 대신하지 않는다)
  bool lookup(const std::string & frame, const rclcpp::Time & stamp, double & x, double & y,
    double & yaw) const;
  // 로봇 자리에서 앞으로 본 띠 꺾은선. 경로가 점 하나(길이 0)면 로봇 방향 곧은 띠
  std::vector<Point2> band(double rx, double ry, double ryaw) const;
  // 새 scan이 있으면 띠 판정을 거르개에 넣는다(state_mutex_를 잡은 채 부른다)
  void observe(double rx, double ry, double ryaw);
  // 경로를 map에 놓았고 마지막으로 map에 놓은 scan이 scan_timeout_s 안이면 참(state_mutex_를 잡은 채)
  bool sensing(double now) const;
  bool personNear(double now);
  void setWait(bool waiting);
  // goal이 끝나거나 취소되어 계산이 멈출 때: 기다리던 중이면 지켜보기로 넘긴다
  void stopComputing();
  // 계산이 멈춘 동안 신호 타이머가 부른다: 지켜보는 중이면 scan으로 기다림을 다시 매긴다.
  // 매길 수 없으면(자세 · scan 없음) 값 없음(신호는 kStaleS 뒤 거짓)
  std::optional<bool> idleTick();
  // 감지 상태 한 줄(JSON)을 만들어 diag_topic에 낸다. 일(event)이 있으면 바로, 없으면 publish_hz로
  // 솎는다. diag_topic이 비면 아무것도 안 한다(state_mutex_를 잡은 채 부른다)
  void sendDiag(double now, const Decision & d, bool near, const char * event);
  // 기다림이 끝났다: 고정 띠를 놓고 까닭을 적는다(state_mutex_를 잡은 채)
  void endWait(const char * reason);
  // 노드 이름마다 하나(같은 프로세스에 controller_server가 둘이어도 섞이지 않게)
  static std::shared_ptr<WaitSignal> signalFor(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic,
    double period_s);

  std::string name_;
  rclcpp::Logger logger_{rclcpp::get_logger("PeopleStop")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  pluginlib::ClassLoader<nav2_core::Controller> loader_;
  nav2_core::Controller::Ptr inner_;

  PeopleParams p_;
  std::string map_frame_{"map"};
  std::string base_frame_{"base_footprint"};
  int occupied_threshold_{65};
  bool use_person_near_{false};
  double person_near_timeout_s_{0.5};
  double peers_timeout_s_{3.0};
  double period_s_{0.2};
  static constexpr double kComputeGapS = 0.25;  // 이만큼 계산이 없으면 계산이 멈춘 것으로 본다
  static constexpr double kWatchMoveM = 0.05;  // 지켜보는 동안 로봇이 이만큼 움직이면(물러남 등) 그친다

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr person_sub_;
  rclcpp::Subscription<fleet_interfaces::msg::RobotStatusArray>::SharedPtr peers_sub_;
  std::shared_ptr<WaitSignal> signal_;
  bool activated_{false};

  // 콜백(주 실행기)과 계산(controller 스레드)이 같이 쓴다
  std::mutex mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  bool scan_new_{false};
  NearTable table_;
  bool person_near_{false};
  double person_near_at_{-1.0};
  std::vector<Circle> peers_;
  double peers_at_{-1.0};
  std::string self_;

  // controller 스레드와 신호 타이머가 같이 쓴다(state_mutex_). 잠그는 순서: 신호 mutex -> state_mutex_
  std::mutex state_mutex_;
  std::vector<Point2> path_;
  bool path_ok_{true};
  double last_stamp_{-1.0};  // 마지막으로 본 scan의 header 시각(같거나 이른 scan은 새 것이 아니다)
  double scan_ok_stamp_{-1.0};  // 마지막으로 map에 놓은 scan의 header 시각
  ObstacleFilter filter_;  // 띠 거르개. 고정 띠가 있으면 고정 띠, 없으면 지금 경로의 띠
  ObstacleFilter now_filter_;  // 고정 띠가 있는 동안만: 지금 경로의 띠(없으면 비어 있다)
  WaitGate gate_;
  bool last_wait_{false};
  bool blind_logged_{false};
  bool watch_{false};
  Point2 watch_at_{};
  std::chrono::steady_clock::time_point computed_at_{};
  bool watch_placed_{false};  // watch_at_을 정했는가(취소 때 자세가 없었으면 다음에 자세를 얻을 때 정한다)
  bool scan_failed_{false};  // 가장 최근 새 scan을 map에 놓지 못했다(다시 놓을 때까지 볼 수 없다)
  static constexpr double kFutureS = 0.1;  // scan 시각이 지금보다 이만큼 넘게 뒤면 시계가 뒤로 간 것
  static constexpr double kJumpBackS = 1.0;  // 새 scan이 마지막 본 시각보다 이만큼 넘게 이르면 시계가 뒤로 간 것
  // 저장한 scan 시각과 거르개를 비운다(시계가 뒤로 갔을 때)
  void forgetScans();

  // 지켜보기 기준 자리에서 kWatchMoveM 넘게 움직였는가. 기준 자리가 없으면 지금 자리로 정하고 거짓(state_mutex_)
  bool watchMoved(double rx, double ry);
  // 지켜보기를 끝낸다: 기다림 끝, 거르개 비움, 고정 띠를 놓고 까닭을 적는다(state_mutex_를 잡은 채)
  void endWatch(double now, bool near, const char * reason, const Decision & d);
  // 고정 띠를 놓는다: 지금 경로 띠의 거르개를 filter_로 넘기고 held_를 비운다(기다림은 그대로, state_mutex_)
  void dropHeld();
  // 거르개 뒤 띠 안 물체: filter_ 또는 now_filter_, 둘 다면 가까운 쪽. 없으면 nullptr(state_mutex_)
  const BandHit * bandObstacle() const;

  // 기다림 고정 띠(hold_band_on_wait, 기본 끔). 켜면 기다리는 동안 기다림을 시작한 때의 띠(held_)와 지금 경로의
  // 띠를 둘 다 본다(이어짐은 띠마다 거르개 하나씩, 어느 쪽이든 물체면 물체, 거리는 가까운 쪽). 다시 출발은 두 띠가 resume_s 비고 로봇 둘레
  // resume_clear_radius_m 안에도 덩어리가 없을 때만이다
  bool hold_band_{false};
  double resume_clear_radius_m_{0.27};
  // 12-06 둘레 검사의 앞쪽 판(resume_clear_ahead, 기본 끔): 둘레 반경 안이면서 고정 띠나 지금 띠의 앞쪽, 중심선에서
  // resume_clear_half_width_m 안인 점만 센다(옆에 서거나 오가는 사람, 로봇 뒤의 사람은 다시 출발을 막지 않는다)
  bool resume_ahead_{false};
  double resume_half_m_{0.12};
  // 12-06 기다림 상한(wait_cap_s, 0 = 끔): 한 기다림이 이보다 길면 계산을 PatienceExceeded로 끝낸다(선 채로,
  // people_wait는 참 그대로). cap_reported_: 이번 기다림에서 상한을 넘었다고 이미 적었는가
  double wait_cap_s_{0.0};
  bool cap_reported_{false};
  // 상한 표지(cap_topic): 상한을 넘긴 기다림이 이어지는 동안 참. 바뀔 때만 낸다(state_mutex_)
  bool capped_{false};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr cap_pub_;
  void setCapped(bool capped);
  // 비전 종류 게이트(vision_kind_gate, 기본 끔): 띠 안 물체 기다림에서 판단 결과가 object · robot이면 상한을 넘긴
  // 것처럼 바로 실패로 끝낸다(선 채로). 켰을 때만 구독한다. vision_blocked_: 이번 기다림에서 막았는가(state_mutex_)
  VisionGateParams vision_;
  bool vision_blocked_{false};
  std::string vision_reason_;  // 마지막 판단 까닭(state_mutex_)
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr vision_sub_;
  std::vector<VisionDetection> vision_dets_;  // mutex_
  double vision_at_{-1.0};  // 받은 단조 시각(s), mutex_
  static double steadyS();
  std::vector<Point2> held_;  // 비면 고정 띠 없음(남은 경로를 따른다)
  int held_seq_{0};  // held_를 그린 경로 번호
  std::vector<Point2> line_;  // 마지막으로 본 띠
  std::vector<Point2> now_line_;  // 마지막으로 본 지금 경로의 띠(고정 띠가 없으면 line_과 같다)
  BandHit scan_hit_;  // 마지막 scan의 띠 판정(거르기 전, 고정 띠가 있으면 두 띠를 합친 것)
  BandHit held_hit_;  // 마지막 scan의 고정 띠 판정(held_가 있을 때만)
  BandHit now_hit_;  // 마지막 scan의 지금 경로 띠 판정
  BandHit around_hit_;  // 마지막 scan의 둘레 판정(hold_band_일 때만 잰다)
  // 경로: 내용이 바뀔 때마다 번호를 하나 올린다(같은 경로를 다시 받으면 그대로)
  std::vector<Point2> plan_pts_;
  int plan_seq_{0};
  double plan_at_{-1.0};
  bool plan_event_{false};
  std::string wait_reason_;  // obstacle | person_near
  std::string end_reason_;  // 마지막 기다림이 풀린 까닭
  // 감지 상태 기록(diag_topic, 기본 빈 문자열 = 끔): std_msgs/String에 JSON 한 줄
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr diag_pub_;
  std::string last_diag_;
  std::chrono::steady_clock::time_point diag_at_{};

  // 이 인스턴스의 기다림(신호 mutex로 지킨다)
  bool sig_wait_{false};
  std::chrono::steady_clock::time_point sig_at_{};
};

}  // namespace pode_people_stop

#endif  // PODE_PEOPLE_STOP__PEOPLE_STOP_HPP_
