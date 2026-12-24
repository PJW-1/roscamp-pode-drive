#!/usr/bin/env bash
# 사람 앞 네 방식 비교 판(README.md). 사용(WSL): run.sh <OUT> <OVL 폴더> [장면 ...]
# 무거운 작업 잠금 둘을 쥐고 돈다. 끝난 판은 건너뛰므로 끊기면 같은 명령으로 잇는다. 코드 · 설정이 처음과 다르면 잇지 않는다(4).
# Gazebo가 메모리를 계속 먹으므로 bench.py가 여유가 모자라면 스스로 끝내고, 여기서 Gazebo를 새로 띄워 이어 간다.
# 환경 변수: PP_REPEATS(판 수, 기본 scenes.yaml), PP_ARMS("stop3 table predict"), PP_CONFIG,
# PP_POLICY(policy 방식의 체크포인트, D:/... 처럼 torch 쪽 파이썬이 읽는 경로)
set -o pipefail
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
OUT=${1:?out}; OVL=${2:?overlay}; shift 2; CAMP=/mnt/c/Users/pjw/ros2camp
WS=${PP_WS:-$HOME/gg_build/isaac_escape_052ad4777/src}
CONFIG=${PP_CONFIG:-$HERE/scenes.yaml}
[ $# = 0 ] && set -- carry_cross  # 판정하는 장면만 (docs/rl_person_fusion_2026-12-23.md 4절)
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; source "$OVL/install/local_setup.bash"
export PILOT_PYTHON=${PILOT_PYTHON:-/mnt/c/Users/pjw/AppData/Local/Programs/Python/Python312/python.exe}
export PP_POLICY=${PP_POLICY:-}; CKPT=; [ -z "$PP_POLICY" ] || CKPT=$(wslpath -u "$PP_POLICY") || exit 2
mkdir -p "$OUT/legs"
exec 8>>"$CAMP/.heavy_run.lock" 9>>"$CAMP/.heavy_run.lock2"
flock -n 8 && flock -n 9 || { echo "another heavy run holds a lock"; exit 3; }
{ echo "ws $WS ovl $OVL"; sha256sum "$CONFIG" "$OVL/source.sha256" "$HERE"/{gate,gate_node,scene,bench}.py "$REPO"/tools/nav_bench/{bench_node,movers,metrics}.py \
    "$REPO"/tools/vision_stand_in/person_detections.py "$REPO"/learning/store_arena/{pilot_live,policy_live,vision_sim,person_velocity,symmetry_check,scan_follow,person_table,person_band,person_rule,arena_spec,route_spec}.py \
    "$REPO"/learning/goal_reach/task_spec.py; } > "$OUT/config.new"
[ -f "$OUT/config.txt" ] || cp "$OUT/config.new" "$OUT/config.txt"
cmp -s "$OUT/config.new" "$OUT/config.txt" || { echo "the code or the config changed, see $OUT/config.new"; exit 4; }
if [ -n "$CKPT" ]; then  # 정책은 뒤에 더할 수 있다. 더한 뒤로는 같은 체크포인트만
  sha256sum "$CKPT" > "$OUT/policy.new"
  [ -f "$OUT/policy.txt" ] || cp "$OUT/policy.new" "$OUT/policy.txt"
  cmp -s "$OUT/policy.new" "$OUT/policy.txt" || { echo "another checkpoint, see $OUT/policy.new"; exit 4; }
fi
CHILD=; trap '[ -n "$CHILD" ] && { kill -TERM $CHILD; wait $CHILD; }; exit 130' INT TERM
RC=0
for scene in "$@"; do
  while :; do
    rm -f "$OUT/$scene/bench.out"  # 지난 실행의 "done"을 이번 것으로 읽지 않게
    before=$(find "$OUT/legs" -name "${scene}_*.json" | wc -l)
    BENCH_LOCK= BENCH_DOMAIN=${PP_DOMAIN:-74} BENCH_REPEATS=${PP_REPEATS:-} BENCH_CONTROLLERS=${PP_ARMS:-} BENCH_NODE="$HERE/bench.py" BENCH_CONFIG="$CONFIG" \
      BENCH_LAUNCH_ARGS="cmd_from:=cmd_vel_gated vision_obstacles:=true goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g" \
      "$REPO/tools/nav_bench/run_bench.sh" "$OUT" "$scene" &
    CHILD=$!; wait $CHILD; rc=$?; CHILD=
    [ "$rc" = 0 ] && grep -q "bench $scene: done" "$OUT/$scene/bench.out" && break
    after=$(find "$OUT/legs" -name "${scene}_*.json" | wc -l)
    [ "$rc" = 0 ] && [ "$after" -gt "$before" ] || { echo "$scene stopped without progress, rc $rc"; RC=1; break; }
    sleep 10
  done
done
echo "rc $RC $(date -Is)" | tee -a "$OUT/runs.txt"; exit $RC
