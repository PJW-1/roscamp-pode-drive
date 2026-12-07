// 비전 종류 게이트(vision_kind_gate): 띠 안 판단 결과가 object · robot이면 기다리지 않고 막힘으로 끝낸다.
// 설계 results/2026-12-07/people_stop_vision_gate/DESIGN.md. ROS 없이 시험한다
#ifndef PODE_PEOPLE_STOP__VISION_GATE_HPP_
#define PODE_PEOPLE_STOP__VISION_GATE_HPP_

#include <string>
#include <vector>

#include "pode_people_stop/people_rule.hpp"

namespace pode_people_stop
{

// vision/detections 한 개: base_footprint 좌표(앞 +, 왼쪽 +)
struct VisionDetection
{
  std::string class_id;
  double score{0.0};
  double x{0.0};
  double y{0.0};
};

struct VisionGateParams
{
  bool enabled{false};  // vision_kind_gate
  double stale_s{0.5};  // 받은 지 이보다 오래면 끊김
  double score_min{0.5};  // object · robot으로 믿는 가장 낮은 점수
  double still_mps{0.01};  // 막아도 이 속도 아래로 선 뒤에 goal을 끝낸다(nav_bench STILL_MPS와 같다)
  double still_radps{0.05};
};

enum class VisionVerdict { KEEP_WAIT, GATE_BLOCK };

struct VisionGateResult
{
  VisionVerdict verdict{VisionVerdict::KEEP_WAIT};
  const char * reason{"off"};
};

// now_s · received_s는 같은 단조 시계(받은 적 없으면 received_s < 0).
// lines는 map 틀 띠 꺾은선들(하나라도 안이면 띠 안), robot · yaw는 map 틀 base_footprint 자세.
// 띠 판정은 alongBand와 같다
VisionGateResult visionGate(
  const VisionGateParams & p, double now_s, double received_s,
  const std::vector<VisionDetection> & detections, const std::vector<std::vector<Point2>> & lines,
  const Point2 & robot, double yaw, double front, double half);

// 로봇이 섰는가: v · w는 controller_server가 넘긴 지금 속도
bool visionStanding(const VisionGateParams & p, double v, double w);

}  // namespace pode_people_stop

#endif  // PODE_PEOPLE_STOP__VISION_GATE_HPP_
