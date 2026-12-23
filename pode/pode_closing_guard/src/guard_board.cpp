#include "pode_closing_guard/guard_board.hpp"

#include <algorithm>

namespace pode_closing_guard
{

namespace
{
constexpr double kActiveFreshS = 0.5;
// 마지막 막기 표시에서 이만큼 안에 다시 걸리면 같은 막기로 보고 상한을 이어서 잰다. 진행 검사의 시간
// (Nav2 movement_time_allowance 10 s, PoseProgressChecker 3 s)보다 짧은 풀림을 모두 이어야 풀렸다 걸리기를
// 되풀이해 정체를 끝없이 가리는 일이 없다
constexpr int64_t kJoinNs = 10000000000;
}  // namespace

GuardBoard & GuardBoard::instance()
{
  static GuardBoard board;
  return board;
}

void GuardBoard::mark(const std::string & key, bool active, int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  Entry & e = entries_[key];
  if (active) {
    // 새 막기: 처음이거나, 마지막 막기 표시에서 kJoinNs가 넘었을 때(풀림 표시가 언제 왔든, 낡은 표시였든)
    if (!e.seen || now_ns - e.last_ns > kJoinNs || now_ns < e.last_ns) {
      e.since_ns = now_ns;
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
