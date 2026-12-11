#!/usr/bin/env bash
# 옆면 카트 판 전 확인(헤드리스, Gazebo 없음): 1 cm 지도(arena_v7_a1)에 카트를 칠하고 NavFn 첫 계획을 하나 받아
# 카트 옆을 지나는지 본다. 원본 origin/feat/lattice-hall-2026-12-09 results/2026-12-10/lattice_gz4/plan_check.sh.
# 바꾼 것: NavFn 하나, 환경은 w6_env.sh + BUILD_DIR/local_setup.bash, 도메인 PLAN_DOMAIN(기본 149) · LOCALHOST,
#          bench.launch.py는 같은 폴더 사본. 판단 · 기다림(planner 60 s, costmap 5 s, 묻기 60 s)은 원본 그대로.
# 사용(WSL): BUILD_DIR=<install> bash plan_check.sh OUT
# 끝 코드 0 = 카트 옆을 지남, 1 = 돌아감 · 계획 없음, 2 = 환경 · 계획기 문제
set -u
here=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
out=${1:?OUT}
[ -n "${BUILD_DIR:-}" ] && [ -f "$BUILD_DIR/local_setup.bash" ] || { echo "BUILD_DIR must be a colcon install"; exit 2; }
set +u
# shellcheck disable=SC1091
source "${W6_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}" || exit 2
# shellcheck disable=SC1091
source "$BUILD_DIR/local_setup.bash" || exit 2
set -u
export ROS_DOMAIN_ID=${PLAN_DOMAIN:-149} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
case $ROS_DOMAIN_ID in 5[7-9]|6[0-6]) echo "domain $ROS_DOMAIN_ID is used by pc/central tests"; exit 2 ;; esac
if ros2 topic list --no-daemon --spin-time 3 2>/dev/null | grep -q '^/pode'; then
  echo "pode topics visible on domain $ROS_DOMAIN_ID: stop"; exit 2
fi
mkdir -p "$out"
python3 "$here/plan_check.py" make "$out" || exit 2
pg=
cleanup() {
  [ -n "$pg" ] || return 0
  kill -INT -- "-$pg" 2>/dev/null
  for _ in $(seq 20); do kill -0 "$pg" 2>/dev/null || break; sleep 0.5; done
  kill -KILL -- "-$pg" 2>/dev/null
  wait "$pg" 2>/dev/null
  pg=
}
trap 'cleanup; exit 130' INT TERM
trap cleanup EXIT
setsid ros2 launch "$here/bench.launch.py" params:="$out/navfn.params.yaml" > "$out/navfn.launch.log" 2>&1 < /dev/null &
pg=$!
ok=
for _ in $(seq 60); do
  if ros2 lifecycle get /pode1/planner_server 2>/dev/null | grep -q '^active'; then ok=1; break; fi
  sleep 1
done
[ -n "$ok" ] || { echo "navfn planner_server not active in 60 s"; exit 2; }
sleep 5  # costmap(1 Hz)이 지도와 keepout 마스크를 받을 때까지
timeout 60 python3 "$here/plan_check.py" call "$out" || { echo "navfn call failed"; exit 2; }
cleanup
python3 "$here/plan_check.py" judge "$out"
