#pragma once

#include <cstdint>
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

// 메시지 하나를 받은 결과. wrong_frame, malformed, bad_stamp는 kept처럼 붙잡은 목표를 그대로 둔다.
// bad_stamp: header 방식에서 stamp가 받은 시각보다 앞선다(다른 시계로 찍힌 stamp는 만료되지 않는다)
enum class VisionMsgResult { target, none, kept, wrong_frame, malformed, bad_stamp };

class VisionTracker
{
public:
  // frame: 메시지 header.frame_id가 같아야 하는 좌표계(위치를 그 좌표계로 읽는다)
  VisionTracker(
    const std::string & frame = "base_link", VisionStampMode mode = VisionStampMode::receipt,
    double fixed_delay_s = 0.2);
  // 시각은 노드 시계의 나노초다(초를 double로 빼면 실제 시각에서 0.5 s 경계가 어긋난다)
  VisionMsgResult receive(const vision_msgs::msg::Detection3DArray & msg, int64_t receipt_ns);
  // now_ns의 붙잡은 목표. 지금이 받은 시각(header 방식은 stamp)보다 앞서면 지난 시간을 0으로 본다
  HeldTarget held(int64_t now_ns) const;
  void clear();
  const std::string & frame() const {return frame_;}

private:
  std::string frame_;
  VisionStampMode mode_;
  int64_t fixed_delay_ns_;
  HeldTarget target_{};
  // receipt 방식이면 받은 시각, header 방식이면 header.stamp(나노초)
  int64_t time_ns_{0};
};

}  // namespace pode_rl_controller
