#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace pode_closing_guard
{

struct Twist2
{
  double v;
  double w;
};

// ---- 라이다 한 장 -> base 기준 1도 레이 360개(pode_rl_controller scan_to_rays와 같은 규칙) ----
// 레이 k는 base 기준 -180 + k도에 가장 가까운 빔. 반환이 없거나 범위 밖이면 kRayFar(2 m), 그보다 먼 값도 2 m로 자른다
constexpr int kRays = 360;
constexpr double kRayFar = 2.0;

struct ScanView
{
  double angle_min;
  double angle_increment;
  double range_min;
  double range_max;
  const std::vector<float> * ranges;
};

// lidar_yaw: base 기준 라이다의 yaw(rad). unknown_no_return이면 반환이 없거나 범위 밖이거나 스캔이 덮지 않은
// 레이는 kRayFar 대신 nan(모름)
std::vector<float> scan_to_rays(const ScanView & scan, double lidar_yaw, bool unknown_no_return = false);

// ---- 다가옴 막기(task_spec.ClosingGuard와 같은 판정, 기준 스캔과 유지는 시각으로) ----
// pode_rl_controller/src/closing_guard.cpp를 옮긴 것이다. 판정은 같은 시험 자료(closing_cases.json)로 같게 둔다.
// 기본값은 긴 창이다: 걸리는 여유(closing_mps * lookback_s)가 8 cm라 스캔 잡음 0.02 m에 걸리지 않는다
struct ClosingParams
{
  double stop_range{0.0};
  double half_width_deg{60.0};
  double lookback_s{1.0};
  double spread_deg{4.0};
  double closing_mps{0.08};
  double hold_s{0.3};
  int min_rays{2};
  // 참이면 nan 레이(모름)를 먼 점으로 바꾸지 않는다: 지금 스캔의 nan 레이는 걸리지 않고, 옛 스캔의 nan 레이는
  // 지금 자세로 옮길 때 점을 만들지 않는다. 거짓이면 RL 판과 같이 nan · +-inf를 100 m로 바꾼다
  bool unknown_no_return{false};
};

void check_closing_params(const ClosingParams & p);

// 옛 스캔의 점들이 서 있었다면 지금 레이마다 보일 가장 가까운 거리(task_spec.static_ranges)
std::vector<double> static_ranges(
  const std::vector<float> & rays, double x, double y, double yaw, double x_now, double y_now,
  double yaw_now, int spread_bins);

class ClosingGuard
{
public:
  explicit ClosingGuard(const ClosingParams & p = ClosingParams{});
  bool enabled() const;
  const ClosingParams & params() const;
  // 스캔 하나를 넣고 이번에 걸렸는지를 돌려준다. x, y는 라이다 원점, yaw는 base의 yaw
  // mask: 0이 아닌 칸의 레이는 이 스캔의 판정에서 뺀다(이력에는 그대로 남는다). mask보다 뒤의 레이는 빼지 않는다
  bool add_scan(
    const std::vector<float> & rays, double x, double y, double yaw, double stamp, double now,
    const std::vector<uint8_t> * mask = nullptr);
  bool holding(double now) const;
  Twist2 apply(const Twist2 & target, double now) const;
  void reset();
  size_t history_size() const;
  // 마지막으로 걸린 스캔에서 조건을 채운 레이 번호(정면 부채꼴 · 거리 · 다가옴). 나란히 min_rays개가 아니어도 모두 담는다
  const std::vector<int> & caught() const;

private:
  struct Frame
  {
    std::vector<float> rays;
    double x;
    double y;
    double yaw;
    double stamp;
  };
  bool judge(
    const Frame & ref, const Frame & cur, std::vector<int> & caught,
    const std::vector<uint8_t> * mask) const;

  ClosingParams p_;
  std::deque<Frame> history_;
  bool have_hit_{false};
  double last_hit_{0.0};
  std::vector<int> caught_;
};

}  // namespace pode_closing_guard
