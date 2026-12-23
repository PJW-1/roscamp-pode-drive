#include "pode_closing_guard/guard_progress_checker.hpp"

#include <cmath>
#include <stdexcept>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pode_closing_guard/guard_board.hpp"

namespace pode_closing_guard
{

using nav2_util::declare_parameter_if_not_declared;
using rclcpp::ParameterValue;

namespace
{
constexpr char kSelf[] = "pode_closing_guard::GuardProgressChecker";
}

GuardProgressChecker::GuardProgressChecker()
: loader_("nav2_core", "nav2_core::ProgressChecker")
{
}

nav2_core::ProgressChecker::Ptr GuardProgressChecker::createInner(const std::string & type)
{
  return loader_.createSharedInstance(type);
}

void GuardProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & plugin_name)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("GuardProgressChecker: unable to lock node");
  }
  name_ = plugin_name;
  clock_ = node->get_clock();
  logger_ = node->get_logger();
  key_ = node->get_fully_qualified_name();
  const std::string n = plugin_name + ".";
  declare_parameter_if_not_declared(
    node, n + "closing_guard_inner_progress_checker", ParameterValue(std::string("")));
  declare_parameter_if_not_declared(node, n + "closing_guard_excuse_s", ParameterValue(20.0));
  declare_parameter_if_not_declared(node, n + "closing_guard_grace_s", ParameterValue(1.0));
  const std::string type = node->get_parameter(n + "closing_guard_inner_progress_checker").as_string();
  cap_s_ = node->get_parameter(n + "closing_guard_excuse_s").as_double();
  grace_s_ = node->get_parameter(n + "closing_guard_grace_s").as_double();
  if (type.empty() || type == kSelf) {
    throw std::runtime_error(
      "GuardProgressChecker " + plugin_name +
      ": closing_guard_inner_progress_checker must name another progress checker");
  }
  if (!(std::isfinite(cap_s_) && cap_s_ > 0.0 && cap_s_ <= 120.0)) {
    throw std::runtime_error(
      "GuardProgressChecker " + plugin_name + ": closing_guard_excuse_s must be in (0, 120]");
  }
  if (!(std::isfinite(grace_s_) && grace_s_ >= 0.0 && grace_s_ <= 10.0)) {
    throw std::runtime_error(
      "GuardProgressChecker " + plugin_name + ": closing_guard_grace_s must be in [0, 10]");
  }
  // 안쪽 검사는 같은 이름으로: 그 파라미터를 같은 블록에서 그대로 읽는다
  inner_ = createInner(type);
  inner_->initialize(parent, plugin_name);
  RCLCPP_INFO(
    logger_, "closing guard: %s excuses the closing stop and dodge (up to %.1f s, grace %.1f s), "
    "inner %s", plugin_name.c_str(), cap_s_, grace_s_, type.c_str());
}

bool GuardProgressChecker::check(geometry_msgs::msg::PoseStamped & current_pose)
{
  bool capped = false;
  const bool excused = GuardBoard::instance().excused(
    key_, clock_->now().nanoseconds(), grace_s_, cap_s_, &capped);
  if (capped && !was_capped_) {
    ++capped_;
    RCLCPP_WARN(
      logger_, "CLOSING_PROGRESS_CAP %s: the closing guard held over %.1f s, progress is checked again",
      name_.c_str(), cap_s_);
  }
  was_capped_ = capped;
  if (excused) {
    // 서 있는 동안의 자리를 기준으로 삼지 않게 안쪽을 되돌린다(다음 검사가 그 자리부터 다시 잰다)
    inner_->reset();
    excused_ += was_excused_ ? 0 : 1;
    was_excused_ = true;
    return true;
  }
  was_excused_ = false;
  return inner_->check(current_pose);
}

void GuardProgressChecker::reset()
{
  inner_->reset();
}

}  // namespace pode_closing_guard

PLUGINLIB_EXPORT_CLASS(pode_closing_guard::GuardProgressChecker, nav2_core::ProgressChecker)
