#!/usr/bin/env bash
# README 0.10 기록용 판: release/demo-1214b 빌드(rel_headless.sh가 만든 ~/gg_build/r1214/release/src/install)에서
# H4 1판을 청소 로봇 plan_keep 끔(cleaner_plan_keep:=false)으로 돈다. 판정 · 합격은 없고 h4_judge 항목 · 도크 확인을 기록만 한다.
#   MSYS_NO_PATHCONV=1 wsl -e bash <이 스크립트>     (칸 1을 스스로 잡는다. 차 있으면 75로 끝난다)
# 끝 코드: run_h4.sh의 끝 코드, 1 설정 문제, 75 칸이 차 있음
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
L=$HOME/ros2camp/.heavy_run.lock
R=${R:-$HOME/gz_runs/r1214/b1_pk0}
BUILD_DIR=${BUILD_DIR:-$HOME/gg_build/r1214/release/src/install}
SRC=$(cd "$BUILD_DIR/.." && pwd) || exit 1
[ -e "$R" ] && { echo "R=$R already exists: use a new R"; exit 1; }
[ "$(cat "$BUILD_DIR/.built_head" 2>/dev/null)" = "$(git -C "$SRC" rev-parse HEAD)" ] || { echo "build is not from source HEAD"; exit 1; }
exec 9>>"$L"
flock -n 9 || { echo "$(date '+%F %T') slot 1 busy: not started"; exit 75; }
echo "$(date '+%F %T') slot 1 taken by pid $$ (extra_pk0)"
mkdir -p "$R"
git -C "$SRC" rev-parse HEAD > "$R/rel_commit.txt"
HEAVY_LOCK=$L HEAVY_LOCK_HELD=1 BUILD_DIR=$BUILD_DIR R=$R H4_DOMAIN=87 bash "$S/ngc/h4/run_h4.sh" 1 1; rc=$?
d=$R/h4/1_on
if [ -d "$d" ]; then
  python3 "$SRC/results/2026-12-11/team_dev_sync/g4/dock_check.py" "$d" --json "$d/dock.json" > "$d/dock.txt" 2>&1
  echo "dock rc=$?" | tee -a "$R/extra_pk0.log"
  # 청소 로봇이 실제로 길 유지 없이 떴는지: launch.log에서 pode3 plan_keep 노드 · move_plan_source_topic 줄을 남긴다
  grep -nE 'pode3.*(plan_keep|plan_kept)|move_plan_source_topic|cleaner_plan_keep' "$d/launch.log" | head -20 > "$R/pk_evidence.txt"
fi
echo "$(date '+%F %T') run_h4 rc=$rc; slot 1 released" | tee -a "$R/extra_pk0.log"
exit $rc
