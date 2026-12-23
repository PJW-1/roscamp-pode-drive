#!/usr/bin/env bash
# README.md 3절의 Gazebo 비교: 시나리오 넷 x controller 넷 x 5판 = 80판. 사용(WSL): gz.sh <install 폴더가 든 작업 공간> <OUT>
# 무거운 작업 잠금 둘을 쥐고 돈다(run_bench.sh의 기본 잠금은 폴더라 잠금 파일이 있으면 못 잡는다. 그래서 비우고 밖에서 쥔다).
# 끝난 시나리오(legs가 20개)는 건너뛰므로 끊기면 같은 명령으로 잇는다. 끊긴 시나리오는 legs를 지우고 처음부터 다시 잰다.
# 빌드 · 설정 · 정책의 해시가 처음과 다르면 잇지 않는다(4). 빠진 판이 있으면 1로 끝난다. 멈추려면 이 스크립트에 TERM을 보낸다(자식을 먼저 정리한다).
set -o pipefail
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
WS=$1; OUT=$2; CAMP=/mnt/c/Users/pjw/ros2camp; N=${GZ_REPEATS:-5}
CTRL="FollowPathRLShimSym FollowPathRLShimSymStop FollowPathRLShimE1 FollowPathRLShimE1Stop"
[ -f "$WS/install/setup.bash" ] || { echo "no $WS/install"; exit 2; }
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
mkdir -p "$OUT/legs"
exec 8>>"$CAMP/.heavy_run.lock" 9>>"$CAMP/.heavy_run.lock2"
flock -n 8 && flock -n 9 || { echo "another heavy run holds a lock"; exit 3; }
{ echo "ws $WS repeats $N"; sha256sum "$HERE/gz_overrides.yaml" "$REPO/docs/rl_tracks_2026-11-26/gz_demo.yaml" \
    "$WS"/install/pode_rl_controller/lib/libpode_rl_controller.so \
    "$WS"/install/pode_rl_controller/share/pode_rl_controller/policies/store_arena_{demohistsym,escape_E1}/*; } > "$OUT/config.new"
[ -f "$OUT/config.txt" ] || cp "$OUT/config.new" "$OUT/config.txt"
cmp -s "$OUT/config.new" "$OUT/config.txt" || { echo "the build or the config changed, see $OUT/config.new"; exit 4; }
date -Is >> "$OUT/gz.txt"; BAD=0; CHILD=
trap '[ -n "$CHILD" ] && { kill -TERM $CHILD; wait $CHILD; }; exit 130' INT TERM
for s in ${GZ_SCENES:-l_once m_once j_cross k_cross}; do
  have=$(ls "$OUT/legs" | grep -c "^${s}_")
  [ "$have" = $((4 * N)) ] && { echo "$s: done"; continue; }
  rm -f "$OUT/legs/${s}_"*.json
  BENCH_LOCK= BENCH_DOMAIN=72 BENCH_REPEATS=$N BENCH_LAUNCH_ARGS="aisle_first:=true plan_keep:=false nav_log_level:=info" \
    BENCH_CONFIG="$REPO/docs/rl_tracks_2026-11-26/gz_demo.yaml" BENCH_OVERRIDES="$HERE/gz_overrides.yaml" \
    BENCH_CONTROLLERS="$CTRL" "$REPO/tools/nav_bench/run_bench.sh" "$OUT" "$s" 8>&- 9>&- &
  CHILD=$!; wait $CHILD || { echo "$s: rc $?" | tee -a "$OUT/gz.txt"; BAD=1; }
  CHILD=
  [ "$(ls "$OUT/legs" | grep -c "^${s}_")" = $((4 * N)) ] || BAD=1
done
date -Is >> "$OUT/gz.txt"; exit $BAD
