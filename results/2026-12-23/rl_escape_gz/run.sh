#!/usr/bin/env bash
# 탈출 RL만 따로 재는 Gazebo 판(README.md). 사용(WSL): run.sh <OUT> [자세 수(도구 확인용)]
# 무거운 작업 잠금 둘을 쥐고 돈다(자식도 쥔다: 이 스크립트만 죽어도 Gazebo가 도는 동안은 안 풀린다). 끝난 자세는 건너뛰므로(무효 판은 다시 잰다) 끊기면 같은 명령으로 잇는다. 빌드 · 설정이 처음과 다르면 잇지 않는다(4).
set -o pipefail
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); REPO=$(cd "$HERE/../../.." && pwd)
OUT=$1; CAMP=/mnt/c/Users/pjw/ros2camp
WS=${ESC_WS:-$HOME/gg_build/isaac_escape_052ad4777/src}; OVL=${ESC_OVL:-$HOME/gg_build/rl_escape_ovl}
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; source "$OVL/install/local_setup.bash"
mkdir -p "$OUT/legs"
exec 8>>"$CAMP/.heavy_run.lock" 9>>"$CAMP/.heavy_run.lock2"
flock -n 8 && flock -n 9 || { echo "another heavy run holds a lock"; exit 3; }
{ echo "ws $WS"; sha256sum "$HERE"/{overrides.yaml,poses.json,escape_bench.py} \
    "$REPO"/tools/nav_bench/{bench_node,movers,metrics}.py $(find "$OVL/install" -name '*.so' | sort) "$WS"/install/pode_rl_controller/lib/libpode_rl_controller.so \
    "$WS"/install/pode_rl_controller/share/pode_rl_controller/policies/store_arena_escape_E1/*; } > "$OUT/config.new"
[ -f "$OUT/config.txt" ] || cp "$OUT/config.new" "$OUT/config.txt"
cmp -s "$OUT/config.new" "$OUT/config.txt" || { echo "the build or the config changed, see $OUT/config.new"; exit 4; }
CHILD=; trap '[ -n "$CHILD" ] && { kill -TERM $CHILD; wait $CHILD; }; exit 130' INT TERM
BENCH_LOCK= BENCH_DOMAIN=73 BENCH_REPEATS=${2:-} BENCH_NODE="$HERE/escape_bench.py" BENCH_CONFIG="$HERE/poses.json" \
  BENCH_OVERRIDES="$HERE/overrides.yaml" BENCH_LAUNCH_ARGS="nav_log_level:=info" \
  BENCH_CONTROLLERS="FollowPathRLEscape FollowPathRLEscapeNoStop FollowPathMPPI_G_settle_A3_e_f_g" \
  "$REPO/tools/nav_bench/run_bench.sh" "$OUT" ${ESC_KINDS:-shelf box keepout} &
CHILD=$!; wait $CHILD; RC=$?; CHILD=
echo "rc $RC $(date -Is)" | tee -a "$OUT/runs.txt"; exit $RC
