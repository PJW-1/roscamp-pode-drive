#!/usr/bin/env bash
# 4차 판 전 확인(헤드리스): 옆면 카트를 칠한 지도로 NavFn · Lattice(pad 0.01) 첫 계획을 하나씩 받아 카트 옆을 지나는지 본다.
#   source ~/ros2camp/academy_1207_pm/simenv.sh 75; source <install>/setup.bash; bash plan_check.sh OUT
# 무거운 작업 잠금 안에서 돌린다. 끝 코드 0 = 둘 다 카트 옆을 지남, 1 = 하나라도 돌아감, 2 = 환경 · 계획기 문제
set -u
here=$(cd "$(dirname "$0")" && pwd)
prep=$(cd "$here/../../2026-12-09/lattice_prep" && pwd)
out=${1:?OUT}
case ${ROS_DOMAIN_ID:-} in ''|6|81|84) echo "use simenv.sh <sim domain> first"; exit 2 ;; esac
[ "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" = LOCALHOST ] || { echo "need LOCALHOST discovery"; exit 2; }
if ros2 topic list 2>/dev/null | grep -q '^/pode'; then echo "pode topics visible on domain $ROS_DOMAIN_ID: stop"; exit 2; fi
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
for v in navfn lattice_r005_noae_pad001; do
  setsid ros2 launch "$prep/bench.launch.py" params:="$out/$v.params.yaml" > "$out/$v.launch.log" 2>&1 < /dev/null &
  pg=$!
  ok=
  for _ in $(seq 60); do
    if ros2 lifecycle get /pode1/planner_server 2>/dev/null | grep -q '^active'; then ok=1; break; fi
    sleep 1
  done
  [ -n "$ok" ] || { echo "$v planner_server not active in 60 s"; exit 2; }
  sleep 5  # costmap(1 Hz)이 지도와 keepout 마스크를 받을 때까지
  timeout 60 python3 "$here/plan_check.py" call "$out" "$v" || { echo "$v call failed"; exit 2; }
  cleanup
done
python3 "$here/plan_check.py" judge "$out"
