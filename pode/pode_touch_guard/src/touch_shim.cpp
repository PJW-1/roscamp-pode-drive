#include "pode_touch_guard/touch_shim.hpp"

#include <mutex>
#include <stdexcept>
#include <vector>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pode_touch_guard/ros.hpp"
#include "tf2/time.h"

namespace pode_touch_guard
{

using nav2_util::declare_parameter_if_not_declared;
using rclcpp::ParameterValue;

namespace
{
constexpr char kSelf[] = "pode_touch_guard::TouchShim";
constexpr double kFar = 1e9;
}  // namespace

TouchShim::TouchShim()
: loader_("nav2_core", "nav2_core::Controller")
{
}

nav2_core::Controller::Ptr TouchShim::createInner(const std::string & type)
{
  return loader_.createSharedInstance(type);
}

// ---- 수명 주기 ----

void TouchShim::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("TouchShim: unable to lock node");
  }
  plugin_name_ = name;
  logger_ = node->get_logger();
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  const std::string n = name + ".";
  declare_parameter_if_not_declared(
    node, n + "touch_inner_controller", ParameterValue(std::string("")));
  declare_parameter_if_not_declared(node, n + "touch_look_s", ParameterValue(look_s_));
  const std::string type = node->get_parameter(n + "touch_inner_controller").as_string();
  if (type.empty() || type == kSelf) {
    throw std::runtime_error(
      "TouchShim " + name + ": touch_inner_controller must name another controller");
  }
  look_s_ = node->get_parameter(n + "touch_look_s").as_double();
  if (!(look_s_ >= 0.5 && look_s_ <= 5.0)) {
    throw std::runtime_error("TouchShim " + name + ": touch_look_s must be in [0.5, 5.0]");
  }
  // 안쪽 controller는 같은 이름으로: 그 파라미터를 그대로 읽는다
  inner_ = createInner(type);
  inner_->configure(parent, name, tf, costmap_ros);
  RCLCPP_INFO(
    logger_, "touch guard: %s looks %.1f s ahead, inner %s", name.c_str(), look_s_, type.c_str());
}

void TouchShim::cleanup()
{
  inner_->cleanup();
  inner_.reset();
  touch_.reset();
}

void TouchShim::activate() {inner_->activate();}
void TouchShim::deactivate() {inner_->deactivate();}
bool TouchShim::cancel() {return inner_->cancel();}

void TouchShim::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  inner_->setSpeedLimit(speed_limit, percentage);
}

// goal이 끝날 때 불린다. 같은 goal의 경로를 다시 받을 때(setPlan)는 처음 자리를 지우지 않는다:
// 지우면 조금씩 파고드는 되풀이를 막지 못한다
void TouchShim::reset()
{
  touch_.reset();
  inner_->reset();
}

void TouchShim::setPlan(const nav_msgs::msg::Path & path)
{
  plan_ = path;
  inner_->setPlan(path);
}

// ---- 속도 하나 ----

double TouchShim::left(const geometry_msgs::msg::PoseStamped & pose) const
{
  if (plan_.poses.empty()) {
    return kFar;
  }
  double x = pose.pose.position.x, y = pose.pose.position.y;
  if (plan_.header.frame_id != pose.header.frame_id) {
    try {
      const auto m = tf_->lookupTransform(
        plan_.header.frame_id, pose.header.frame_id, tf2::TimePointZero).transform;
      const double yaw = 2.0 * std::atan2(m.rotation.z, m.rotation.w);
      const double px = x, py = y;
      x = m.translation.x + std::cos(yaw) * px - std::sin(yaw) * py;
      y = m.translation.y + std::sin(yaw) * px + std::cos(yaw) * py;
    } catch (const tf2::TransformException &) {
      return kFar;
    }
  }
  std::size_t at = 0;
  double best = kFar;
  for (std::size_t i = 0; i < plan_.poses.size(); ++i) {
    const auto & p = plan_.poses[i].pose.position;
    const double d = std::hypot(p.x - x, p.y - y);
    if (d < best) {
      best = d;
      at = i;
    }
  }
  double sum = best;
  for (std::size_t i = at; i + 1 < plan_.poses.size(); ++i) {
    const auto & a = plan_.poses[i].pose.position, & b = plan_.poses[i + 1].pose.position;
    sum += std::hypot(b.x - a.x, b.y - a.y);
  }
  return sum;
}

geometry_msgs::msg::TwistStamped TouchShim::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  const auto cmd = inner_->computeVelocityCommands(pose, velocity, goal_checker);
  if (pose.header.frame_id != costmap_ros_->getGlobalFrameID()) {
    throw nav2_core::ControllerTFError("TouchShim: the pose is not in the costmap frame");
  }
  if (!touch_) {
    touch_ = std::make_unique<Touch>(bodyOf(costmap_ros_->getRobotFootprint()));
  }
  const Pose now = poseOf(pose.pose);
  const auto ahead = rollOut(
    now, cmd.twist.linear.x, cmd.twist.angular.z, look_s_, left(pose));
  std::string why;
  {
    auto * costmap = costmap_ros_->getCostmap();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
    why = touch_->check(gridOf(*costmap), now, ahead);
  }
  if (!why.empty()) {
    // controller_server가 속도 0을 내고 failure_tolerance 동안 다시 해 본 뒤 goal을 끝낸다(RPP의 충돌 검사와 같다)
    throw nav2_core::NoValidControl("TouchShim " + plugin_name_ + ": " + why);
  }
  return cmd;
}

}  // namespace pode_touch_guard

PLUGINLIB_EXPORT_CLASS(pode_touch_guard::TouchShim, nav2_core::Controller)
