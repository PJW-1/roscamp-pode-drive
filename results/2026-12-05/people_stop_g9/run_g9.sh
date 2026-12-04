#!/usr/bin/env bash
# TT-73 관제 판 G9 한 판(WSL): Gazebo + 관제(pode1 한 대, gz_v7_g9) + 상자 놓기 + bag, 끝나면 판정 입력 파일을 만든다.
#   results/2026-12-05/people_stop_g9/run_g9.sh 1     # 판 폴더 ~/gz_runs/people_g9/run_1
# 환경 변수:
#   G9_SETUP   source할 install(기본 ~/gg_build/w5_people/install/setup.bash)
#   G9_DOMAIN  ROS_DOMAIN_ID(기본 93)
#   G9_WHEN    상자 놓는 때: start(기본, 관제가 뜨기 전) 또는 entry(pode1이 통로에 들어선 때). README.md 1절
#   G9_WALL_S  launch 벽시계 상한 s(기본 1200). 넘으면 SIGINT
#   G9_COMMIT  기록할 코드 커밋(WSL git은 Windows worktree를 못 읽으므로 넘긴다)
#   G9_LOCK    무거운 실행 잠금 폴더(기본 /mnt/c/Users/pjw/ros2camp/.heavy_run.lock, run_bench.sh와 같은 규칙). 비우면 잠그지 않는다
# 끝 조건: 시나리오 모니터가 끝내면(주문 1건 출고 + 주차, 또는 timeout_s 600 시뮬 s) launch가 스스로 끝난다.
N=${1:?usage: run_g9.sh RUN_NUMBER}
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
SCENARIO=$ROOT/sim/fleet_gz_sim/scenarios/gz_v7_g9.yaml
# ROS setup은 정의 안 된 변수를 읽으므로 set -u 전에 source한다
source "${G9_SETUP:-$HOME/gg_build/w5_people/install/setup.bash}"
set -u
export ROS_DOMAIN_ID=${G9_DOMAIN:-93} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_IP=127.0.0.1 GZ_PARTITION=people_g9_$ROS_DOMAIN_ID
grep -qi microsoft /proc/version 2>/dev/null && export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
WHEN=${G9_WHEN:-start}
CAP=${G9_WALL_S:-1200}
LOCKD=${G9_LOCK-/mnt/c/Users/pjw/ros2camp/.heavy_run.lock}
OUT=$HOME/gz_runs/people_g9
R=$OUT/run_$N
HAVE_LOCK=0
mine() { for p in /proc/[0-9]*; do { tr '\0' '\n' < "$p/environ"; } 2>/dev/null | grep -qx "G9_RUN=$$" && echo "${p#/proc/}"; done; }
stop_all() {
  rest=$(mine); [ -n "$rest" ] && { kill -INT $rest 2>/dev/null; sleep 10; }
  rest=$(mine); [ -n "$rest" ] && { kill -9 $rest 2>/dev/null; sleep 1; }
  [ "$HAVE_LOCK" = 1 ] && rm -rf "$LOCKD"; HAVE_LOCK=0
}
trap stop_all EXIT
trap 'exit 130' INT TERM
if [ -n "$LOCKD" ]; then
  for i in $(seq 120); do
    mkdir "$LOCKD" 2>/dev/null && { HAVE_LOCK=1; break; }
    [ "$i" = 1 ] && echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"
    sleep 60
  done
  [ "$HAVE_LOCK" = 1 ] || { echo "no lock, stop"; exit 3; }
  echo "people_g9 $$ run_$N $(date -Is)" > "$LOCKD/owner"
fi
# 잠금을 쥔 뒤에 본다(기다리는 동안 다른 판이 같은 폴더를 만들 수 있다). 오래된 잠금은 run_bench.sh처럼 손대지 않는다
[ -e "$R" ] && { echo "$R already exists"; exit 2; }
mkdir -p "$R"
cd "$R" || exit 2
echo "run_$N start $(date -Is) domain $ROS_DOMAIN_ID when $WHEN commit ${G9_COMMIT:-$(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)}" | tee -a "$OUT/runs.txt"
G9_RUN=$$ ros2 bag record -o "$R/bag" /pode1/sim/truth /pode1/people_wait > bag.out 2>&1 &
BAG=$!
G9_RUN=$$ python3 "$HERE/place_box.py" --when "$WHEN" --out "$R/box_placed.json" > place_box.out 2>&1 &
G9_RUN=$$ timeout --signal=INT --kill-after=30 "$CAP" ros2 launch fleet_gz_sim gz.launch.py \
  layout:=v7 scenario:="$SCENARIO" people_stop:=true gui:=false rviz:=none \
  fleet_record:=true result_dir:="$R" > launch.out 2>&1
rc=$?
# bag은 SIGINT 뒤 30 s까지 기다리고, 안 끝나면 kill -9
kill -INT "$BAG" 2>/dev/null
for i in $(seq 30); do kill -0 "$BAG" 2>/dev/null || break; sleep 1; done
kill -0 "$BAG" 2>/dev/null && { echo "bag did not stop in 30 s, kill -9" | tee -a bag.out; kill -9 "$BAG" 2>/dev/null; }
wait "$BAG" 2>/dev/null
stop_all
python3 "$HERE/judge_g9.py" --export "$R"
echo "run_$N end $(date -Is) launch exit $rc ($([ $rc = 124 ] && echo wall cap)) $(grep -o 'scenario [A-Z]*:.*results' launch.out | tail -1)" | tee -a "$OUT/runs.txt"
