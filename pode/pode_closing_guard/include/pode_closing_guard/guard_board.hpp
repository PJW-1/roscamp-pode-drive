#pragma once

#include <cstdint>
#include <limits>
#include <map>
#include <mutex>
#include <string>

namespace pode_closing_guard
{

// ---- 막기 상태판: 한 프로세스(controller_server) 안에서 ClosingGuardShim이 쓰고 GuardProgressChecker가 읽는다 ----
// 키는 노드의 전체 이름(로봇 이름공간 포함)이라 한 프로세스에 로봇이 여럿이어도 섞이지 않는다. 시각은 노드 시계(ns)
class GuardBoard
{
public:
  static GuardBoard & instance();

  // 이번 주기에 막기 · 비키기 · 기다림 중인지 적는다. x, y는 그때 로봇 자리(모르면 nan)
  void mark(
    const std::string & key, bool active, int64_t now_ns,
    double x = std::numeric_limits<double>::quiet_NaN(),
    double y = std::numeric_limits<double>::quiet_NaN());
  // 막기가 지금이거나 grace_s 안에 있었고, 이어진 막기가 cap_s를 넘지 않았으면 참. capped는 상한을 넘었는지.
  // 막는 중 표시도 0.5 s(grace_s가 더 길면 grace_s) 넘게 새로 적히지 않으면 낡은 것으로 본다
  bool excused(
    const std::string & key, int64_t now_ns, double grace_s, double cap_s, bool * capped = nullptr) const;
  void clear(const std::string & key);

private:
  struct Entry
  {
    bool active{false};
    int64_t since_ns{0};
    int64_t last_ns{0};
    bool seen{false};
    // 이어진 막기를 시작한 자리(로봇 자리를 받은 때만)
    bool anchored{false};
    double anchor_x{0.0};
    double anchor_y{0.0};
    // 마지막으로 자리를 받은 막는 중 표시의 자리(앞 막기가 끝난 자리)
    bool ended{false};
    double end_x{0.0};
    double end_y{0.0};
    // 다시 걸렸는데 그때 자리를 몰라 아직 견주지 못함: 자리를 처음 받는 표시에서 견준다
    bool recheck{false};
  };
  mutable std::mutex mutex_;
  std::map<std::string, Entry> entries_;
};

}  // namespace pode_closing_guard
