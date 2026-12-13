#!/usr/bin/env bash
# 원판 바퀴 A2 네 판 + B2 몸 여유 네 판(사용자 12-13 15:55 · 16:1x). 새 holder가 칸 1을 쥔 뒤 멈춤 파일을 지우고 돈다
W=/mnt/c/Users/pjw/ros2camp/wt/tbwatch-1213/results/2026-12-13/turn_band_watch
ROOT=$HOME/gz_runs/turn_band_watch_2026-12-13
LOG=$ROOT/seq_disc2.log
say() { echo "== $(date +%T) $*" | tee -a "$LOG"; }
held_now() {  # hold.pid의 프로세스가 살아 있고 칸 1 잠금을 쓰기 잠금으로 쥐었는지
  local p fd
  p=$(cat "$ROOT/hold.pid" 2>/dev/null) || return 1
  [ -n "$p" ] && [ -d /proc/$p ] || return 1
  for fd in /proc/$p/fd/*; do
    [ "$(readlink -f "$fd" 2>/dev/null)" = "$(readlink -f "$HOME/ros2camp/.heavy_run.lock")" ] || continue
    grep -q '^lock:.*WRITE' "/proc/$p/fdinfo/${fd##*/}" 2>/dev/null && return 0
  done
  return 1
}
say "waiting for the new holder"
until held_now; do sleep 5; done
say "holder pid $(cat "$ROOT/hold.pid")"
rm -f "$HOME/gz_runs/ca1213n.pause" && say "removed ca1213n.pause"
for p in navfn smac2d; do
  say "start: WHEEL_SHAPE=disc REPEATS=2 watch_planner.sh $p"
  WHEEL_SHAPE=disc REPEATS=2 bash "$W/planner/watch_planner.sh" "$p" >> "$LOG" 2>&1
  say "end rc=$? ($p)"
done
for pad in 0.005 0.01; do
  say "start: WHEEL_SHAPE=disc WATCH_LOCAL_PAD=$pad REPEATS=2 watch_tb.sh a3g (pre scene)"
  WHEEL_SHAPE=disc WATCH_LOCAL_PAD=$pad REPEATS=2 bash "$W/watch_tb.sh" a3g >> "$LOG" 2>&1
  say "end rc=$? (pad $pad)"
done
bash "$W/watch_tb.sh" release >> "$LOG" 2>&1
say "all done, slot 1 released"
