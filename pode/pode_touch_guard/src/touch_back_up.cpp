#include "pode_touch_guard/touch_back_up.hpp"

#include <cmath>
#include <mutex>
#include <stdexcept>
#include <vector>

#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pode_touch_guard/ros.hpp"

namespace pode_touch_guard
{

using nav2_behaviors::ResultStatus;
using nav2_behaviors::Status;
using Result = nav2_msgs::action::BackUp::Result;
using Base = nav2_behaviors::DriveOnHeading<nav2_msgs::action::BackUp>;

void TouchBackUp::onConfigure()
{
  Base::onConfigure();
  look_s_ = simulate_ahead_time_;
  simulate_ahead_time_ = 0.0;  // 바탕 동작의 검사는 쓰지 않는다. onCycleUpdate가 먼저 본다
  auto node = node_.lock();
  const std::string n = behavior_name_ + ".";
  nav2_util::declare_parameter_if_not_declared(
    node, n + "footprint", rclcpp::ParameterValue(std::string("")));
  nav2_util::declare_parameter_if_not_declared(
    node, n + "patience_s", rclcpp::ParameterValue(patience_s_));
  patience_s_ = node->get_parameter(n + "patience_s").as_double();
  std::vector<geometry_msgs::msg::Point> body;
  if (!nav2_costmap_2d::makeFootprintFromString(
      node->get_parameter(n + "footprint").as_string(), body) || look_s_ <= 0.0)
  {
    throw std::runtime_error(
      "TouchBackUp " + behavior_name_ + ": needs a footprint and simulate_ahead_time > 0");
  }
  touch_ = std::make_unique<Touch>(bodyOf(body));
  std::string topic = "local_costmap/costmap_raw";
  node->get_parameter("local_costmap_topic", topic);
  costmap_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node_, topic);
  nav2_util::declare_parameter_if_not_declared(
    node, n + "stale_s", rclcpp::ParameterValue(stale_s_));
  stale_s_ = node->get_parameter(n + "stale_s").as_double();
  const auto heard = [this](const std::string & frame) {
      std::lock_guard<std::mutex> lock(heard_mutex_);
      heard_frame_ = frame;
      heard_ = clock_->now();
    };
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  whole_ = node->create_subscription<nav2_msgs::msg::Costmap>(
    topic, qos,
    [heard](const nav2_msgs::msg::Costmap::SharedPtr m) {heard(m->header.frame_id);});
  part_ = node->create_subscription<nav2_msgs::msg::CostmapUpdate>(
    topic + "_updates", qos,
    [heard](const nav2_msgs::msg::CostmapUpdate::SharedPtr m) {heard(m->header.frame_id);});
}

void TouchBackUp::onCleanup()
{
  whole_.reset();
  part_.reset();
  costmap_.reset();
  touch_.reset();
}

ResultStatus TouchBackUp::onRun(const std::shared_ptr<const Goal> command)
{
  // Nav2 BackUp과 같게: 부호와 관계없이 뒤로 간다
  auto back = std::make_shared<Goal>(*command);
  back->target.x = -std::abs(command->target.x);
  back->speed = -std::abs(command->speed);
  touch_->reset();
  waiting_ = false;
  return Base::onRun(back);
}

std::string TouchBackUp::trouble(const geometry_msgs::msg::PoseStamped & pose, double left_m)
{
  {
    std::lock_guard<std::mutex> lock(heard_mutex_);
    if (!heard_ || (clock_->now() - *heard_).seconds() > stale_s_) {
      return "the local costmap stopped coming";
    }
    if (heard_frame_ != local_frame_) {
      return "the local costmap is in " + heard_frame_ + ", not in " + local_frame_;
    }
  }
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap;
  try {
    costmap = costmap_->getCostmap();
  } catch (const std::exception & e) {
    return e.what();
  }
  const Pose now = poseOf(pose.pose);
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
  return touch_->check(gridOf(*costmap), now, rollOut(now, command_speed_, 0.0, look_s_, left_m));
}

ResultStatus TouchBackUp::onCycleUpdate()
{
  geometry_msgs::msg::PoseStamped pose;
  if (nav2_util::getCurrentPose(
      pose, *tf_, local_frame_, robot_base_frame_, transform_tolerance_))
  {
    const double gone = std::hypot(
      initial_pose_.pose.position.x - pose.pose.position.x,
      initial_pose_.pose.position.y - pose.pose.position.y);
    const double left = std::abs(command_x_) - gone;
    const std::string why = left > 0.0 ? trouble(pose, left) : "";
    if (!why.empty()) {
      // 선 채로 지도가 새로 오기를 patience_s_까지 기다린다(controller의 failure_tolerance와 같은 뜻)
      stopRobot();
      const rclcpp::Time now = clock_->now();
      if (!waiting_) {
        waiting_ = true;
        since_ = now;
      }
      if ((now - since_).seconds() < patience_s_) {
        return ResultStatus{Status::RUNNING, Result::NONE};
      }
      RCLCPP_WARN(logger_, "%s: %s", behavior_name_.c_str(), why.c_str());
      return ResultStatus{Status::FAILED, Result::COLLISION_AHEAD};
    }
    waiting_ = false;
  }
  return Base::onCycleUpdate();  // 자리를 모르면 여기서 끝난다
}

}  // namespace pode_touch_guard

PLUGINLIB_EXPORT_CLASS(pode_touch_guard::TouchBackUp, nav2_core::Behavior)
