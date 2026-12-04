// PeopleStop: 다른 controller를 품고, 경로 띠 안의 지도에 없는 점(사람) 앞에서 명령을 줄이거나 세운다(TT-73)
// 설계 docs/design_people_stop_2026-12-05.md
#ifndef PODE_PEOPLE_STOP__PEOPLE_STOP_HPP_
#define PODE_PEOPLE_STOP__PEOPLE_STOP_HPP_

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "fleet_interfaces/msg/robot_status_array.hpp"
#include "nav2_core/controller.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "pode_people_stop/people_rule.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"

namespace pode_people_stop
{

// 한 controller_server 안의 PeopleStop들이 같이 쓰는 기다림 신호. 켜져 있는 동안(activate ~ deactivate)
// 5 Hz로 늘 낸다(참이든 거짓이든, RELIABLE · VOLATILE, depth 10). 값은 마지막으로 계산한 controller의 것
struct WaitSignal
{
  std::mutex mutex;
  bool waiting{false};
  int active{0};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr pub;
  rclcpp::TimerBase::SharedPtr timer;
  void publish();
};

class PeopleStop : public nav2_core::Controller
{
public:
  PeopleStop();
  ~PeopleStop() override = default;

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
  // map 틀 (x, y, yaw). 실패하면 false
  bool lookup(const std::string & frame, const rclcpp::Time & stamp, double & x, double & y,
    double & yaw) const;
  // 새 scan이 있으면 띠 판정을 거르개에 넣는다
  void observe(double rx, double ry);
  void setWait(bool waiting);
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

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr person_sub_;
  rclcpp::Subscription<fleet_interfaces::msg::RobotStatusArray>::SharedPtr peers_sub_;
  std::shared_ptr<WaitSignal> signal_;
  bool activated_{false};

  // 콜백(주 실행기)과 계산(controller 스레드)이 같이 쓴다
  std::mutex mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  double scan_received_{-1.0};
  bool scan_new_{false};
  NearTable table_;
  bool person_near_{false};
  double person_near_at_{-1.0};
  std::vector<Circle> peers_;
  double peers_at_{-1.0};
  std::string self_;

  // 계산 스레드만 쓴다
  std::vector<Point2> path_;
  ObstacleFilter filter_;
  WaitGate gate_;
  bool last_wait_{false};
  bool blind_logged_{false};
};

}  // namespace pode_people_stop

#endif  // PODE_PEOPLE_STOP__PEOPLE_STOP_HPP_
