#include "pode_people_stop/vision_gate.hpp"

#include <cmath>

namespace pode_people_stop
{

VisionGateResult visionGate(
  const VisionGateParams & p, double now_s, double received_s,
  const std::vector<VisionDetection> & detections, const std::vector<std::vector<Point2>> & lines,
  const Point2 & robot, double yaw, double front, double half)
{
  if (!p.enabled) {
    return {VisionVerdict::KEEP_WAIT, "off"};
  }
  const double age = now_s - received_s;
  if (received_s < 0.0 || age < 0.0 || age > p.stale_s) {
    return {VisionVerdict::KEEP_WAIT, "stale"};
  }
  for (const auto & d : detections) {
    if (d.class_id == "camera_lost") {
      return {VisionVerdict::KEEP_WAIT, "camera_lost"};
    }
    if (d.class_id == "scan_lost") {
      return {VisionVerdict::KEEP_WAIT, "scan_lost"};
    }
  }
  // 띠 안 것만 센다. 사람 > 모름 · 낮은 점수 > 물체 · 로봇
  const double c = std::cos(yaw), s = std::sin(yaw);
  bool person = false, unknown = false, low = false, object = false, other_robot = false;
  for (const auto & d : detections) {
    const Point2 m{robot.x + c * d.x - s * d.y, robot.y + s * d.x + c * d.y};
    bool inside = false;
    for (const auto & line : lines) {
      inside = inside || alongBand(line, m, front, half) >= 0.0;
    }
    if (!inside) {
      continue;
    }
    if (d.class_id == "person") {
      person = true;
    } else if (d.class_id == "object" || d.class_id == "robot") {
      if (!(d.score >= p.score_min)) {
        low = true;
      } else if (d.class_id == "object") {
        object = true;
      } else {
        other_robot = true;
      }
    } else {
      unknown = true;
    }
  }
  if (person) {
    return {VisionVerdict::KEEP_WAIT, "person_in_band"};
  }
  if (unknown) {
    return {VisionVerdict::KEEP_WAIT, "unknown_in_band"};
  }
  if (low) {
    return {VisionVerdict::KEEP_WAIT, "low_score_in_band"};
  }
  if (object) {
    return {VisionVerdict::GATE_BLOCK, "object_in_band"};
  }
  if (other_robot) {
    return {VisionVerdict::GATE_BLOCK, "robot_in_band"};
  }
  return {VisionVerdict::KEEP_WAIT, "no_kind_in_band"};
}

bool visionStanding(const VisionGateParams & p, double v, double w)
{
  return std::abs(v) < p.still_mps && std::abs(w) < p.still_radps;
}

}  // namespace pode_people_stop
