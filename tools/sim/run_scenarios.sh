#!/bin/bash
# 가짜 시나리오(sim/fake_robots/scenarios/*.yaml, real_* 제외)를 DB 없는 브리지 대역과 함께 돌려
# 판정 줄(scenario PASS|FAIL ...)을 모아 찍는다.
# 사용: tools/sim/run_scenarios.sh <결과 폴더> [시작 도메인=81] [동시 실행 수=3] [시나리오 이름...]
# 사전: colcon build --packages-up-to fleet_manager fake_robots iponic_bringup service_bridge
# 주의: 시나리오마다 도메인을 하나씩 쓴다(시작 도메인부터 순서대로). 진짜 브리지와 같은 도메인 금지.
REPO=$(cd "$(dirname "$0")/../.." && pwd)
OUT=${1:?"사용: $0 <결과 폴더> [시작 도메인] [동시 실행 수] [시나리오...]"}
BASE=${2:-81}
JOBS=${3:-3}
shift 3 2>/dev/null || shift $#
OUT=$(mkdir -p "$OUT" && cd "$OUT" && pwd)
if [ $# -gt 0 ]; then
  SCS=("$@")
else
  SCS=()
  for f in "$REPO"/sim/fake_robots/scenarios/*.yaml; do
    n=$(basename "$f" .yaml); [[ $n == real_* ]] || SCS+=("$n")
  done
fi

run_one() {  # <시나리오> <도메인>
  local sc=$1 dom=$2 d=$OUT/$1
  mkdir -p "$d"; rm -rf "$d/result"
  cd "$REPO" || exit 9
  FLEET_DOMAIN_ID=$dom FLEET_LOCAL=1 source tools/net/net_ds.sh >/dev/null 2>&1 || exit 9
  source install/setup.bash
  setsid timeout -k 5 450 python3 -m service_bridge.tools.board_trips_stub > "$d/stub.log" 2>&1 &
  local stub=$!
  setsid timeout -k 10 420 ros2 launch iponic_bringup pc.launch.py use_fake:=true \
    scenario:="$sc" result_dir:="$d/result" > "$d/launch.log" 2>&1
  kill -- -"$stub" 2>/dev/null; kill "$stub" 2>/dev/null
  local v; v=$(grep -ho "scenario \(PASS\|FAIL\)[^\"]*" "$d/launch.log" | tail -1)
  echo "$sc: ${v:-NO VERDICT}" > "$d/verdict.txt"
}

i=0
for sc in "${SCS[@]}"; do
  run_one "$sc" $((BASE + i)) &
  i=$((i + 1))
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do sleep 2; done
done
wait
for sc in "${SCS[@]}"; do cat "$OUT/$sc/verdict.txt" 2>/dev/null || echo "$sc: NO VERDICT"; done | tee "$OUT/summary.txt"
! grep -qv ": scenario PASS" "$OUT/summary.txt"
