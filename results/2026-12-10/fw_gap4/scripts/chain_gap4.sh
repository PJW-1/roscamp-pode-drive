#!/usr/bin/env bash
# 12-10 gap4 사슬(계획서 5.1 순서): 두 잠금을 줄 서서 잡고 빌드 → 새 빌드로 단위 시험 → 헤드리스 → Gazebo 판.
# 앞 단계를 못 채우면 그 자리에서 멈춘다. 잠금은 판이 끝날 때까지 쥐고, 판 스크립트에 fd로 물려준다.
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
B=${B:-$HOME/gg_build/fw-gap4-1210}
step() { echo "== $1 $(date -Is)"; }
step "wait locks"
exec 8> "$HOME/ros2camp/.heavy_run.lock" || exit 1
flock 8 || { echo "heavy lock failed; stop"; exit 1; }
exec 7> "$HOME/ros2camp/academy_1207_pm/gz.lock" || exit 1
flock 7 || { echo "gz lock failed; stop"; exit 1; }
step "locks held"
st=$(git -C "$W" status --porcelain) || { echo "git status failed; stop"; exit 1; }
[ -z "$st" ] || { echo "worktree dirty; stop"; exit 1; }
# 단위 시험 기록과 헤드리스 결과는 커밋마다 새 폴더(앞 커밋의 결과를 덮지 않는다). 잠금을 잡은 뒤 HEAD로 정한다
REV=$(git -C "$W" rev-parse --short HEAD) || exit 1
L=${L:-$HOME/gz_runs/fw_gap4_1210_unit_$REV}
HR=${HR:-$HOME/gz_runs/fw_gap4_1210_headless_$REV}
echo "rev $REV unit $L headless $HR"
step "build"
# 저장소의 빌드 스크립트를 그대로 돌린다(B에 복사한 낡은 사본을 쓰지 않게)
W="$W" B="$B" bash "$HERE/build_gap4.sh" || { echo "build failed; stop"; exit 1; }
step "unit tests"
mkdir -p "$L"
(
  set +u
  source /opt/ros/jazzy/setup.bash
  source "$HOME/pinky_pro/install/local_setup.bash"
  source "$HOME/ros2_ws/install/local_setup.bash"
  source "$B/install/local_setup.bash"
  export ROS_DOMAIN_ID=63 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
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
    > "$L/tools.txt" 2>&1 || rc=1
  tail -n 2 "$L"/*.txt
  exit $rc
) || { echo "unit tests failed; stop (see $L)"; exit 1; }
step "headless"
R=$HR bash "$HERE/headless_gap4.sh" || { echo "headless failed; stop (see $HR)"; exit 1; }
step "gazebo"
LOCKS_INHERITED=1 bash "$HERE/run_gap4.sh"
rc=$?
step "end rc $rc"
exit $rc
