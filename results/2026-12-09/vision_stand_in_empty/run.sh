#!/usr/bin/env bash
# 비전 대역 헤드리스 판 N번(기준: criteria.md). Gazebo는 쓰지 않는다.
# 사용: run.sh <판 수>   환경 변수: WS_INSTALL(기본 ~/gg_build/b2-empty-1209/install), DOMAIN(기본 74), RAW_ROOT
# 종료 코드: 0 모두 통과, 1 불합격(조기 종료 포함), 5 준비 실패
set -u
N=${1:-5}
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
DOMAIN=${DOMAIN:-74}
WS_INSTALL=${WS_INSTALL:-/home/ane/gg_build/b2-empty-1209/install}
RAW_ROOT=${RAW_ROOT:-/home/ane/gz_runs/b2-empty-1209}
set +u
source /opt/ros/jazzy/setup.bash
source "$WS_INSTALL/setup.bash"
source /home/ane/ros2camp/academy_1207_pm/simenv.sh "$DOMAIN" || exit 5
set -u
# 실물 토픽이 보이면 멈춘다
if timeout 15 ros2 topic list | grep -qE '^/pode[123]/'; then echo "real topics seen, stop"; exit 5; fi
declare -A seen; fails=0
for i in $(seq 1 "$N"); do
  out=$RAW_ROOT/run_$i
  rm -rf "$out"; mkdir -p "$out"
  # ros2 run을 거치면 TERM이 노드까지 가지 않아 실행 파일을 바로 띄운다
  "$WS_INSTALL/pode_avoidance/lib/pode_avoidance/vision_stand_in" --ros-args -r __ns:=/pode1 -p publish_detections:=true \
    > "$out/stand_in.log" 2>&1 &
  pid=$!
  python3 "$HERE/headless.py" --out "$out" | tee "$out/verdict.txt"
  rc=${PIPESTATUS[0]}
  kill -TERM "$pid" 2>/dev/null; wait "$pid" 2>/dev/null
  [ "$rc" = 5 ] && exit 5
  if [ "$rc" != 0 ]; then
    f=$(sed -n 's/.*failed=\([^ ]*\).*/\1/p' "$out/verdict.txt")
    # 조기 종료: 같은 실패 항목이 두 번이면 멈춘다
    if [ -n "${seen[$f]:-}" ]; then echo "same failure twice ($f), stop after run $i"; exit 1; fi
    seen[$f]=1; fails=$((fails + 1))
  fi
done
[ "$fails" = 0 ] && exit 0 || exit 1
