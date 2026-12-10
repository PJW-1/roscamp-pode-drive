#!/usr/bin/env bash
# 이 실험의 잠금 차례(사용자 18:2x 줄: 사람 모형 Gazebo(준비되면) -> 이 실험 -> MPPI hall 확인 -> 라티스 4차 남은 기록 칸
# -> 청소): 두 잠금(무거운 작업 · Gazebo)을 기다려 잡고 이 실험이 끝날 때까지 쥔다(중간에 남의 판이 끼지 않게).
#   1 빌드(이 작업 트리) -> 2 시험 -> 3 판 전 확인(plan_check.sh) -> OUT/GO 기다림(판 전 Codex 검토)
#   -> 4 이 실험(run_gz.sh) -> 두 잠금을 놓는다. 1 · 2 · 3이 실패하거나 OUT/NO_GO가 생기면 4를 돌지 않는다.
#   빌드 전에 지킬 경로(GUARD)에 커밋 안 된 변경이 없어야 하고, GO 뒤에도 그 경로가 빌드한 커밋과 같아야 4를 돈다
#   (판 전 확인 뒤 코드가 바뀌면 다시 돌린다). 끝 코드는 4의 끝 코드(그 전에 멈추면 2 · 7 · 8 · 9).
#   라티스 4차 남은 기록 칸 · 참고 칸은 차례가 다시 오면 records.sh로 따로 돈다. 판정과 결과 보고는 사람이 한다.
#   go.sh OUT_DIR
# 환경 변수: BUILD(기본 ~/gg_build/lattice-mppi-1210)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
OUT=$(readlink -f "${1:?OUT_DIR}")
BUILD=${BUILD:-$HOME/gg_build/lattice-mppi-1210}
mkdir -p "$OUT"
LOG=$OUT/go.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
LOCK_A=$HOME/ros2camp/.heavy_run.lock
LOCK_B=$HOME/ros2camp/academy_1207_pm/gz.lock
say "두 잠금을 기다림(지금 쥔 일이 끝나기를 기다린다)"
exec 8>>"$LOCK_A" 9>>"$LOCK_B"
flock 8 && flock 9 || { say "flock 실패"; exit 2; }
say "LOCKS TAKEN"
finish() { flock -u 8; flock -u 9; exec 8>&- 9>&-; say "LOCKS RELEASED ($1)"; exit "$2"; }
trap 'finish "신호로 끊김" 130' INT TERM
# 사슬 안 잠금은 이 스크립트가 쥔 실제 잠금 대신 빈 파일을 쓴다(제 잠금에 막히지 않게)
export LOCK_A_INNER=$OUT/inner_a.lock LOCK_B_INNER=$OUT/inner_b.lock

set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_deps_ws/install/setup.bash"
set -u
GUARD="pode sim tools results/2026-12-09/lattice_prep results/2026-12-10/lattice_gz4 results/2026-12-10/lattice_mppi"
changed() {  # 지킬 경로에 커밋 안 된 변경(새 파일 포함)이 있거나 빌드한 커밋과 다르면 그 목록을 찍는다
  # shellcheck disable=SC2086
  { git -C "$ROOT" status --porcelain -- $GUARD; git -C "$ROOT" diff --name-only "$BUILT" HEAD -- $GUARD; } | head -5
}
BUILT=$(git -C "$ROOT" rev-parse HEAD)
[ -z "$(changed)" ] || finish "빌드 전 작업 트리에 커밋 안 된 변경: $(changed | tr '\n' ' ')" 2
say "1 빌드 $(git -C "$ROOT" rev-parse --short HEAD) -> $BUILD"
( cd "$ROOT" && timeout 2400 colcon build --base-paths . --build-base "$BUILD/build" --install-base "$BUILD/install" \
    --packages-up-to fleet_gz_sim pode_timing_shim pode_delay_comp pode_plan_keep ) > "$OUT/build.log" 2>&1 \
  || finish "빌드 실패, $OUT/build.log" 2
say "빌드 끝: $(tail -1 "$OUT/build.log")"

say "2 시험"
( set +u; source "$BUILD/install/setup.bash"; set -u; cd "$ROOT" && timeout 1200 python3 -m pytest -q -p no:cacheprovider \
    pode/pode_nav_config/test tools/test/test_nav_bench.py tools/test/test_mppi_tune.py \
    sim/fleet_gz_sim/test/test_one_pode_wiring.py sim/fleet_gz_sim/test/test_launch_wiring.py \
    sim/fleet_gz_sim/test/test_cmd_response.py sim/fleet_gz_sim/test/test_sim_nav_params.py \
    sim/fleet_gz_sim/test/test_pode_model.py \
    results/2026-12-10/lattice_mppi/test_tools.py results/2026-12-10/lattice_gz4/test_gz_tools.py ) \
  > "$OUT/test.log" 2>&1 || finish "시험 실패, $OUT/test.log" 2
say "시험 끝: $(tail -1 "$OUT/test.log")"

say "3 판 전 확인"
( set +u; source "$BUILD/install/setup.bash"; source "$HOME/ros2camp/academy_1207_pm/simenv.sh" 75 > /dev/null; set -u
  bash "$HERE/plan_check.sh" "$OUT/plan_check" ) > "$OUT/plan_check.log" 2>&1
rc=$?
say "판 전 확인 끝 rc $rc: $(tail -2 "$OUT/plan_check.log" | tr '\n' ' ')"
[ $rc = 0 ] || finish "판 전 확인 미통과(rc $rc), 실험을 돌지 않음" 7

# Gazebo 판은 판 전 Codex 검토를 읽고 고친 뒤에 시작한다: 사람이 OUT/GO(시작) 또는 OUT/NO_GO(그만)를 만든다
say "검토 기다림: $OUT/GO 또는 $OUT/NO_GO"
while [ ! -e "$OUT/GO" ] && [ ! -e "$OUT/NO_GO" ]; do sleep 10; done
[ -e "$OUT/NO_GO" ] && finish "NO_GO: $(cat "$OUT/NO_GO")" 8
[ -z "$(changed)" ] || finish "판 전 확인 뒤 코드가 바뀜($(changed | tr '\n' ' ')): go.sh를 다시 돌린다" 9
say "GO: $(cat "$OUT/GO") (작업 트리 $(git -C "$ROOT" rev-parse --short HEAD), 빌드 · 판 전 확인과 같은 코드)"

say "4 MPPI A3f + 라티스"
LOCK_A=$LOCK_A_INNER LOCK_B=$LOCK_B_INNER GZ_INSTALL=$BUILD/install bash "$HERE/run_gz.sh" "$OUT"
rc=$?
say "실험 사슬 끝 rc $rc ($(cat "$OUT/STOPPED" 2>/dev/null || echo '멈춤 없음'))"

finish "모두 끝 (실험 사슬 rc $rc)" "$rc"
