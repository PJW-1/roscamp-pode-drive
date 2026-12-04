// 끼임 판정 오프라인 재생(TT-75, 12-05): bag에서 뽑은 controller 주기 기록을 ProgressWatch(scan_change)
// 또는 MatchWatch(match)에 넣고 주기마다 판정을 CSV로 낸다. 기록은
// results/2026-12-05/cleaner_stall/replay.py가 만든다.
//
// 입력(작은 끝 이진): int32 빔 수, double angle_min, angle_increment, range_min, range_max,
// laser x, y, yaw. 그 뒤 기록들: char 'o' + double t, v, w, dt | char 's' + double t + float 빔들 |
// char 'e' + double t | char 'c'(goal 사이: 걸어 둠 풀기)
// 쓰기: stall_replay <기록> <scan_change|match|match_window>
// match_window: match와 같되 주기마다 걸어 둠 · 묶음을 푼다. 곧 창마다 따로 낸 표(묶어 둔 처음 scan과
// 걸어 둔 의심이 없는 수)를 본다(재생 분석용)
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "pode_follow_wall/static_watch.hpp"

using pode_follow_wall::MatchWatch;
using pode_follow_wall::Pose2;
using pode_follow_wall::ProgressState;
using pode_follow_wall::ProgressWatch;
using pode_follow_wall::StaticWatchParams;

namespace
{

template<typename T>
bool get(std::ifstream & in, T & v)
{
  return static_cast<bool>(in.read(reinterpret_cast<char *>(&v), sizeof(T)));
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: stall_replay <record> <scan_change|match|match_window>\n";
    return 2;
  }
  std::ifstream in(argv[1], std::ios::binary);
  const std::string mode = argv[2];
  std::int32_t n = 0;
  double amin = 0, inc = 0, rmin = 0, rmax = 0;
  Pose2 laser{0, 0, 0};
  if (!in || !get(in, n) || !get(in, amin) || !get(in, inc) || !get(in, rmin) || !get(in, rmax) ||
    !get(in, laser.x) || !get(in, laser.y) || !get(in, laser.yaw))
  {
    std::cerr << "bad header\n";
    return 2;
  }
  StaticWatchParams p;
  const bool each_window = mode == "match_window";
  p.progress_mode = each_window ? "match" : mode;
  ProgressWatch old(p);
  MatchWatch match(p);
  const bool use_match = p.progress_mode == "match";
  std::printf("t,ready,suspect,no_progress,travel,turn,scan_change,stay,move\n");
  std::vector<float> r(static_cast<std::size_t>(n));
  char kind = 0;
  while (get(in, kind)) {
    double t = 0;
    if (kind == 'c') {
      old.clearLatch();
      match.clearLatch();
      continue;
    }
    if (!get(in, t)) {break;}
    if (kind == 'o') {
      double v = 0, w = 0, dt = 0;
      get(in, v);
      get(in, w);
      get(in, dt);
      if (use_match) {
        match.addOdom(t, v, w, dt);
      } else {
        old.addOdom(t, v, w, dt);
      }
    } else if (kind == 's') {
      in.read(reinterpret_cast<char *>(r.data()), static_cast<std::streamsize>(n * sizeof(float)));
      if (use_match) {
        match.addScan(t, r, amin, inc, rmin, rmax, laser);
      } else {
        old.addScan(t, r, rmin, rmax);
      }
    } else if (kind == 'e') {
      const ProgressState s = use_match ? match.evaluate(t) : old.evaluate(t);
      std::printf("%.3f,%d,%d,%d,%.4f,%.4f,%.4f,%d,%d\n", t, s.ready, s.suspect, s.no_progress,
        s.travel, s.turn, s.scan_change, s.stay_votes, s.move_votes);
      if (each_window) {
        match.clearLatch();
      }
    } else {
      std::cerr << "bad record " << kind << "\n";
      return 2;
    }
  }
  return 0;
}
