#!/usr/bin/env bash
# 12-10 gap4 사슬(계획서 5.1 순서): 두 잠금을 줄 서서 잡고 빌드 → 새 빌드로 단위 시험 → 헤드리스 → Gazebo 판.
# 앞 단계를 못 채우면 그 자리에서 멈춘다. 잠금은 판이 끝날 때까지 쥐고, 판 스크립트에 fd로 물려준다.
# 사용: chain_gap4.sh [--corner]  (--corner: 계획서 8절 판, 헤드리스 · 판 스크립트에 그대로 넘긴다)
# PRE_ONLY=1: 빌드 → 단위 시험 → 헤드리스까지만 돌고 Gazebo 앞에서 끝낸다(gz.lock은 잡지 않는다). 집 PC에서 다른 창의
#   Gazebo 판이 칸 1을 쓰는 동안 칸 2(HEAVY=~/ros2camp/.heavy_run.lock2)로 앞단을 먼저 돌릴 때 쓴다(12-11 21시, 창 3 제안).
#   헤드리스까지 통과하면 $B/pre_ok.txt에 "<HEAD> <TAG>"를 남긴다.
# GZ_ONLY=1: 앞단만 판 뒤 칸 1에서 Gazebo 판만 돈다. 두 잠금을 잡고, 지금 트리가 깨끗하고 pre_ok.txt가 지금 HEAD · 계획과
#   같을 때만 run_gap4.sh를 부른다(빌드 · 시험은 다시 하지 않고, 빌드 커밋 = HEAD는 run_gap4.sh가 다시 본다).
# 모든 모드가 빌드 폴더 잠금($B/.chain.lock)을 끝까지 쥔다: 칸 2의 빌드가 칸 1에서 도는 판의 설치물을 바꾸지 못한다.
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
B=${B:-$HOME/gg_build/fw-gap4-1210}
PLAN=(); TAG=fw_gap4_1210
if [ "$1" = --corner ]; then PLAN=(--corner); TAG=fw_gap4_corner_1211; fi
# shellcheck source=env_gap4.sh
source "$HERE/env_gap4.sh"
step() { echo "== $1 $(date -Is)"; }
if [ "${PRE_ONLY:-0}" = 1 ] && [ "${GZ_ONLY:-0}" = 1 ]; then echo "PRE_ONLY=1 and GZ_ONLY=1 together; stop"; exit 2; fi
PRE_OK=$B/pre_ok.txt
step "wait locks"
# 집 PC 두 칸(사용자 12-11 19시, 창 3이 전함): 칸 2는 HEAVY=~/ros2camp/.heavy_run.lock2와 다른 GZLOCK으로 부른다.
# 판 스크립트(run_gap4.sh)도 같은 두 파일을 보도록 내보낸다
export HEAVY=${HEAVY:-$HOME/ros2camp/.heavy_run.lock} GZLOCK=${GZLOCK:-$HOME/ros2camp/academy_1207_pm/gz.lock}
exec 8> "$HEAVY" || exit 1
flock 8 || { echo "heavy lock failed; stop"; exit 1; }
if [ "${PRE_ONLY:-0}" != 1 ]; then
  exec 7> "$GZLOCK" || exit 1
  flock 7 || { echo "gz lock failed; stop"; exit 1; }
  step "locks held $HEAVY $GZLOCK"
else
  step "lock held $HEAVY (pre-only: no gz.lock, no gazebo)"
fi
mkdir -p "$B" || exit 1
exec 6> "$B/.chain.lock" || exit 1
flock 6 || { echo "build dir lock failed; stop"; exit 1; }
step "build dir lock held $B/.chain.lock"
st=$(rgit "$W" status --porcelain) || { echo "git status failed; stop"; exit 1; }
[ -z "$st" ] || { echo "worktree dirty; stop"; exit 1; }
# 단위 시험 기록과 헤드리스 결과는 커밋마다 새 폴더(앞 커밋의 결과를 덮지 않는다). 잠금을 잡은 뒤 HEAD로 정한다
REV=$(rgit "$W" rev-parse --short HEAD) || exit 1
FULL_REV=$(rgit "$W" rev-parse HEAD) || exit 1
if [ "${GZ_ONLY:-0}" = 1 ]; then
  [ "$(cat "$PRE_OK" 2>/dev/null)" = "$FULL_REV $TAG" ] || {
    echo "no passed pre-only run for $FULL_REV $TAG ($PRE_OK: $(cat "$PRE_OK" 2>/dev/null)); stop"; exit 1; }
  step "gazebo (gz-only after pre-only $(cat "$PRE_OK"))"
  LOCKS_INHERITED=1 bash "$HERE/run_gap4.sh" "${PLAN[@]}"
  rc=$?
  step "end rc $rc"
  exit $rc
fi
rm -f "$PRE_OK" && [ ! -e "$PRE_OK" ] || { echo "cannot clear $PRE_OK; stop"; exit 1; }
L=${L:-$HOME/gz_runs/${TAG}_unit_$REV}
HR=${HR:-$HOME/gz_runs/${TAG}_headless_$REV}
echo "rev $REV unit $L headless $HR"
step "build"
# 저장소의 빌드 스크립트를 그대로 돌린다(B에 복사한 낡은 사본을 쓰지 않게)
W="$W" B="$B" bash "$HERE/build_gap4.sh" || { echo "build failed; stop"; exit 1; }
step "unit tests"
mkdir -p "$L"
(
  set +u
  source_deps || exit 1
  source "$B/install/local_setup.bash"
  export ROS_DOMAIN_ID=38 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  cd "$W" || exit 1
  rc=0
  PYTHONPATH=$W/pc/fleet_core:$PYTHONPATH timeout 1500 python3 -m pytest -q -p no:cacheprovider pc/fleet_core/test \
    > "$L/fleet_core.txt" 2>&1 || rc=1
  timeout 600 python3 -m pytest -q -p no:cacheprovider sim/fleet_gz_sim/test/test_lidar_near.py \
    sim/fleet_gz_sim/test/test_launch_wiring.py pode/pode_nav_config/test/test_nav_config.py \
    pode/pode_nav_config/test/test_nav2_launch.py \
    tools/test/test_real_pode.py > "$L/sim_nav_tools.txt" 2>&1 || rc=1
  # 도구 시험은 약 165 s(무리 멈춤 시험이 INT 뒤 30 s를 기다림)
  PYTHONPATH=$W/pc/fleet_core:$PYTHONPATH timeout 600 python3 -m pytest -q -p no:cacheprovider \
    results/2026-12-10/fw_gap4/scripts/test_analyze_gap4.py results/2026-12-10/fw_gap4/scripts/test_watch_run.py \
    results/2026-12-10/fw_gap4/scripts/test_run_lib.py results/2026-12-10/fw_gap4/scripts/test_build_gap4.py results/2026-12-10/fw_gap4/scripts/test_breakdown_2b.py \
    results/2026-12-10/fw_gap4/scripts/test_env_gap4.py \
    > "$L/tools.txt" 2>&1 || rc=1
  tail -n 2 "$L"/*.txt
  exit $rc
) || { echo "unit tests failed; stop (see $L)"; exit 1; }
step "headless"
R=$HR bash "$HERE/headless_gap4.sh" "${PLAN[@]}" || { echo "headless failed; stop (see $HR)"; exit 1; }
if [ "${PRE_ONLY:-0}" = 1 ]; then
  # 앞단 동안 HEAD나 트리가 바뀌었으면 통과 기록을 남기지 않는다(앞단 끝에 다시 본다)
  now=$(rgit "$W" rev-parse HEAD) && st=$(rgit "$W" status --porcelain) || exit 1
  [ "$now" = "$FULL_REV" ] && [ -z "$st" ] || { echo "HEAD or tree changed during the pre run ($FULL_REV -> $now); no pass record"; exit 1; }
  echo "$FULL_REV $TAG" > "$PRE_OK" || exit 1
  step "pre-only: stop before gazebo"; exit 0
fi
step "gazebo"
LOCKS_INHERITED=1 bash "$HERE/run_gap4.sh" "${PLAN[@]}"
rc=$?
step "end rc $rc"
exit $rc
