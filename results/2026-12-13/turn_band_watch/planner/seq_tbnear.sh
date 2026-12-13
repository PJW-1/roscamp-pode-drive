#!/usr/bin/env bash
# 고친 TB(가까운 점, ~/gg_build/tbnear = fix/turn-band-nearest-1213 28275724a)와 지금 TB(~/gg_build/tbshape)를
# 원판 바퀴 · pre 카트 장면 · 20° p 2(키트 값)로 두 판씩 보기 판. holder(watch_tb.sh hold)가 칸 1을 쥔 뒤 돈다
W=/mnt/c/Users/pjw/ros2camp/wt/tbwatch-1213/results/2026-12-13/turn_band_watch
ROOT=$HOME/gz_runs/turn_band_watch_2026-12-13
LOG=$ROOT/seq_tbnear.log
say() { echo "== $(date +%T) $*" | tee -a "$LOG"; }
held_now() {
  local p fd
  p=$(cat "$ROOT/hold.pid" 2>/dev/null) || return 1
  [ -n "$p" ] && [ -d /proc/$p ] || return 1
  for fd in /proc/$p/fd/*; do
    [ "$(readlink -f "$fd" 2>/dev/null)" = "$(readlink -f "$HOME/ros2camp/.heavy_run.lock")" ] || continue
    grep -q '^lock:.*WRITE' "/proc/$p/fdinfo/${fd##*/}" 2>/dev/null && return 0
  done
  return 1
}
say "waiting for the holder"
until held_now; do sleep 5; done
say "holder pid $(cat "$ROOT/hold.pid")"
for b in tbshape tbnear; do
  say "start: TB_BUILD=~/gg_build/$b WHEEL_SHAPE=disc TB_MIN_DEG=20 TB_SHAPE=2 REPEATS=2 watch_tb.sh tb (pre scene)"
  before=$(ls -d "$ROOT"/watch_tb_* 2>/dev/null | sort | tail -1)
  TB_BUILD=$HOME/gg_build/$b WHEEL_SHAPE=disc TB_MIN_DEG=20 TB_SHAPE=2 REPEATS=2 bash "$W/watch_tb.sh" tb >> "$LOG" 2>&1
  rc=$?
  cell=$(ls -d "$ROOT"/watch_tb_* 2>/dev/null | sort | tail -1)
  if [ -n "$cell" ] && [ "$cell" != "$before" ]; then
    echo "TB_BUILD=$HOME/gg_build/$b" > "$cell/tb_build.txt"
    md5sum "$HOME/gg_build/$b/install/pode_turn_band/lib/libpode_turn_band_plugin.so" >> "$cell/tb_build.txt"
  fi
  say "end rc=$rc ($b, cell ${cell##*/})"
done
bash "$W/watch_tb.sh" release >> "$LOG" 2>&1
say "all done, slot 1 released"
