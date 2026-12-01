#include "pode_rl_controller/vision_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pode_rl_controller
{

VisionStampMode parse_vision_stamp_mode(const std::string & mode)
{
  if (mode == "receipt") {
    return VisionStampMode::receipt;
  }
  if (mode == "header") {
    return VisionStampMode::header;
  }
  throw std::runtime_error(
    "FollowPathRL: vision_stamp_mode must be receipt or header, got '" + mode + "'");
}

double check_vision_fixed_delay(double delay_s)
{
  if (!std::isfinite(delay_s) || delay_s < 0.0) {
    throw std::runtime_error(
      "FollowPathRL: vision_fixed_delay_s must be finite and >= 0, got " +
      std::to_string(delay_s));
  }
  return delay_s;
}

VisionTracker::VisionTracker(
  const std::string & frame, VisionStampMode mode, double fixed_delay_s)
: frame_(frame), mode_(mode), fixed_delay_s_(check_vision_fixed_delay(fixed_delay_s))
{
  if (frame_.empty()) {
    throw std::runtime_error("FollowPathRL: vision_frame must not be empty");
  }
}

VisionMsgResult VisionTracker::receive(
  const vision_msgs::msg::Detection3DArray & msg, double receipt_s)
{
  if (msg.header.frame_id != frame_) {
    return VisionMsgResult::wrong_frame;
  }
  if (msg.detections.empty()) {
    target_ = HeldTarget{};
    return VisionMsgResult::none;
  }
  const auto & d = msg.detections.front();
  if (d.results.empty()) {
    return VisionMsgResult::malformed;
  }
  const std::string & id = d.results.front().hypothesis.class_id;
  if (id == "unknown" || id == "camera_lost") {
    return VisionMsgResult::kept;
  }
  VisionKind kind = VisionKind::person;
  const double x = d.bbox.center.position.x;
  const double y = d.bbox.center.position.y;
  if (!vision_kind(id, kind) || !std::isfinite(x) || !std::isfinite(y)) {
    return VisionMsgResult::malformed;
  }
  target_ = HeldTarget{true, kind, std::hypot(x, y), std::atan2(y, x), 0.0};
  time_s_ = mode_ == VisionStampMode::receipt ? receipt_s :
    msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
  return VisionMsgResult::target;
}

HeldTarget VisionTracker::held(double now_s) const
{
  HeldTarget t = target_;
  if (t.has) {
    const double age = mode_ == VisionStampMode::receipt ?
      (now_s - time_s_) + fixed_delay_s_ : now_s - time_s_;
    t.age_s = std::max(age, 0.0);
  }
  return t;
}

void VisionTracker::clear()
{
  target_ = HeldTarget{};
}

}  // namespace pode_rl_controller
