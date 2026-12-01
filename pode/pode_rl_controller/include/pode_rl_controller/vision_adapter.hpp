#pragma once

#include <string>

#include "pode_rl_controller/observation.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace pode_rl_controller
{

// ---- 비전 어댑터: Detection3DArray -> 붙잡은 목표(docs/rl_vision_detection_format_2026-12-02.md 2, 4절) ----
// receipt: 나이 = (지금 - 받은 시각) + 고정 지연, header: 나이 = 지금 - header.stamp
enum class VisionStampMode { receipt, header };

VisionStampMode parse_vision_stamp_mode(const std::string & mode);
double check_vision_fixed_delay(double delay_s);

// 메시지 하나를 받은 결과. wrong_frame과 malformed는 kept처럼 붙잡은 목표를 그대로 둔다
enum class VisionMsgResult { target, none, kept, wrong_frame, malformed };

class VisionTracker
{
public:
  // frame: 메시지 header.frame_id가 같아야 하는 좌표계(위치를 그 좌표계로 읽는다)
  VisionTracker(
    const std::string & frame = "base_link", VisionStampMode mode = VisionStampMode::receipt,
    double fixed_delay_s = 0.2);
  VisionMsgResult receive(const vision_msgs::msg::Detection3DArray & msg, double receipt_s);
  // now_s의 붙잡은 목표. 나이는 0 아래로 내려가지 않는다(stamp가 지금보다 앞선 경우)
  HeldTarget held(double now_s) const;
  void clear();
  const std::string & frame() const {return frame_;}

private:
  std::string frame_;
  VisionStampMode mode_;
  double fixed_delay_s_;
  HeldTarget target_{};
  // receipt 방식이면 받은 시각, header 방식이면 header.stamp(초)
  double time_s_{0.0};
};

}  // namespace pode_rl_controller
