#!/usr/bin/env bash
# Gazebo 판 전 빌드만(dx_headless.sh의 사본 · 빌드 몫): ~/gg_build/r1214/release를 <커밋>으로 다시 받아 빌드한다(작업자 2, -j2, nice 10).
#   MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/dock-exit-1213/results/2026-12-13/dock_exit/scripts/dx_build.sh <커밋>
REL=$1
[ -n "$REL" ] || { echo "usage: dx_build.sh <commit>"; exit 1; }
KIT=/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts
B=$HOME/gg_build/r1214
SRC=$B/release/src
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive/.git
exec 9> "$B/.rel_headless.lock"
flock -n 9 || { echo "another headless run holds $B"; exit 1; }
LOG=$B/dx_headless.log
log() { echo "$(date -Is) $*" | tee -a "$LOG"; }
log "build-only start REL=$REL"
# 앞 빌드의 시험 기록(release/out)은 빌드가 지우므로 그 커밋 이름으로 옮겨 둔다
old=$(git -C "$SRC" rev-parse --short HEAD 2>/dev/null)
[ -n "$old" ] && [ -d "$B/release/out" ] && { rm -rf "$B/dx_out_$old"; cp -a "$B/release/out" "$B/dx_out_$old"; cp -a "$B/scen_release" "$B/dx_scen_$old" 2>/dev/null; log "kept $old test records in dx_out_$old"; }
case $SRC in "$HOME"/gg_build/r1214/release/src) rm -rf "$SRC" ;; *) exit 1 ;; esac
git clone -q --shared --no-checkout "$REPO" "$SRC" || { log "clone failed"; exit 1; }
git -C "$SRC" -c core.autocrlf=false checkout -q --detach "$REL" || { log "checkout failed"; exit 1; }
REL=$(git -C "$SRC" rev-parse HEAD)
D=$B/colcon_defaults_2.yaml
printf 'build:\n  parallel-workers: 2\n' > "$D"
COLCON_DEFAULTS_FILE=$D MAKEFLAGS=-j2 bash "$KIT/full_tests_rel.sh" build "$REL" > "$B/build.out" 2>&1; brc=$?
log "build-only $REL rc=$brc $(head -1 "$B/release/out/summary.txt" 2>/dev/null)"
exit $brc
