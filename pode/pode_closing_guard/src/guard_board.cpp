#include "pode_closing_guard/guard_board.hpp"

namespace pode_closing_guard
{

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
    if (!e.active) {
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
  if (!e.active && since_last > grace_s) {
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
