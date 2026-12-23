#include "pode_closing_guard/guard_board.hpp"

#include <algorithm>
#include <cmath>

namespace pode_closing_guard
{

namespace
{
constexpr double kActiveFreshS = 0.5;
constexpr int64_t kActiveFreshNs = 500000000;
// 마지막 막기 표시에서 이만큼 안에 다시 걸리면 같은 막기로 보고 상한을 이어서 잰다. 진행 검사의 시간
// (Nav2 movement_time_allowance 10 s, PoseProgressChecker 3 s)보다 짧은 풀림을 모두 이어야 풀렸다 걸리기를
// 되풀이해 정체를 끝없이 가리는 일이 없다
constexpr int64_t kJoinNs = 10000000000;
// 단, 풀렸다가 다시 걸린 자리가 앞 막기가 끝난 자리에서도, 이어진 막기를 시작한 자리에서도 이만큼 넘게
// 떨어졌으면 두 막기 사이에 실제로 나아간 것이니 새 막기로 보고 상한을 처음부터 잰다(사용자 결정 12-23 (가)).
// 막는 중의 움직임(비키기)은 앞 조건이, 비켰다가 처음 자리로 돌아오기는 뒤 조건이 진행에서 뺀다.
// 거리는 진행 검사의 움직임 기준(required_movement_radius 0.05, pode_fsm nav_progress_m 0.05)과 같다.
// 다시 걸린 때 자리를 모르면 나아갔다고 보지 않는다(이어 센다: 정체로 일찍 보는 쪽으로만 틀린다). shim은 막는 중
// 표시를 계산 주기에서만 내고 그 전에 자리를 적으므로 실제로는 늘 자리가 있다
constexpr double kMovedM = 0.05;
}  // namespace

GuardBoard & GuardBoard::instance()
{
  static GuardBoard board;
  return board;
}

void GuardBoard::mark(const std::string & key, bool active, int64_t now_ns, double x, double y)
{
  std::lock_guard<std::mutex> lock(mutex_);
  Entry & e = entries_[key];
  if (active) {
    const bool placed = std::isfinite(x) && std::isfinite(y);
    // 새 막기: 처음이거나, 마지막 막기 표시에서 kJoinNs가 넘었을 때(풀림 표시가 언제 왔든, 낡은 표시였든)
    bool fresh = !e.seen || now_ns - e.last_ns > kJoinNs || now_ns < e.last_ns;
    // 막는 중 표시가 끊기지 않고 이어지는 중인지(직전 표시가 막는 중이고 kActiveFreshS 안)
    const bool going_on = e.seen && e.active && now_ns - e.last_ns <= kActiveFreshNs;
    if (!fresh && !going_on && placed) {
      fresh = e.anchored && e.ended && std::hypot(x - e.end_x, y - e.end_y) > kMovedM &&
        std::hypot(x - e.anchor_x, y - e.anchor_y) > kMovedM;
    }
    if (fresh) {
      e.since_ns = now_ns;
      e.anchored = false;
    }
    if (!e.anchored && placed) {
      e.anchored = true;
      e.anchor_x = x;
      e.anchor_y = y;
    }
    if (placed) {
      e.ended = true;
      e.end_x = x;
      e.end_y = y;
    }
    e.last_ns = now_ns;
    e.seen = true;
  }
  e.active = active;
}

bool GuardBoard::excused(
  const std::string & key, int64_t now_ns, double grace_s, double cap_s, bool * capped) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (capped) {
    *capped = false;
  }
  const auto it = entries_.find(key);
  if (it == entries_.end() || !it->second.seen) {
    return false;
  }
  const Entry & e = it->second;
  const double since_last = (now_ns - e.last_ns) * 1e-9;
  // 시계가 되돌아갔으면(시뮬 다시 시작) 봐주지 않는다
  if (since_last < 0.0) {
    return false;
  }
  // shim은 막는 동안 주기마다 적는다. 막는 중으로 적힌 채 더 적히지 않으면(감싸지 않은 controller로 바뀜,
  // controller가 멈춤) 낡은 표시로 보고 grace와 kActiveFreshS 중 긴 쪽이 지나면 봐주지 않는다
  const double limit = e.active ? std::max(grace_s, kActiveFreshS) : grace_s;
  if (since_last > limit) {
    return false;
  }
  const double stretch = (e.last_ns - e.since_ns) * 1e-9;
  if (stretch > cap_s) {
    if (capped) {
      *capped = true;
    }
    return false;
  }
  return true;
}

void GuardBoard::clear(const std::string & key)
{
  std::lock_guard<std::mutex> lock(mutex_);
  entries_.erase(key);
}

}  // namespace pode_closing_guard
