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
  const vision_msgs::msg::Detection3DArray & msg, int64_t receipt_ns)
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
  int64_t time_ns = receipt_ns;
  if (mode_ == VisionStampMode::header) {
    time_ns = static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL +
      static_cast<int64_t>(msg.header.stamp.nanosec);
    if (time_ns > receipt_ns) {
      return VisionMsgResult::bad_stamp;
    }
  }
  target_ = HeldTarget{true, kind, std::hypot(x, y), std::atan2(y, x), 0.0};
  time_ns_ = time_ns;
  return VisionMsgResult::target;
}

HeldTarget VisionTracker::held(int64_t now_ns) const
{
  HeldTarget t = target_;
  if (t.has) {
    const double passed = static_cast<double>(std::max<int64_t>(now_ns - time_ns_, 0)) * 1e-9;
    t.age_s = mode_ == VisionStampMode::receipt ? passed + fixed_delay_s_ : passed;
  }
  return t;
}

void VisionTracker::clear()
{
  target_ = HeldTarget{};
}

}  // namespace pode_rl_controller
