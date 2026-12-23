#include "pode_closing_guard/guard_board.hpp"

#include <algorithm>

namespace pode_closing_guard
{

namespace
{
constexpr double kActiveFreshS = 0.5;
// 이보다 짧게 풀렸다 다시 걸리면 같은 막기로 보고 상한을 처음부터 재지 않는다(grace 상한과 같다)
constexpr int64_t kJoinNs = 2000000000;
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
    // 새 막기: 처음이거나, 풀린 지 kJoinNs가 넘었거나, 막는 중 표시가 kJoinNs 넘게 끊겼다가(낡은 표시) 다시 왔을 때
    const bool fresh_release = !e.active && now_ns - e.released_ns <= kJoinNs && now_ns >= e.released_ns;
    const bool fresh_active = e.active && now_ns - e.last_ns <= kJoinNs && now_ns >= e.last_ns;
    if (!e.seen || !(fresh_release || fresh_active)) {
      e.since_ns = now_ns;
    }
    e.last_ns = now_ns;
    e.seen = true;
  }
  if (!active && e.active) {
    e.released_ns = now_ns;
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
