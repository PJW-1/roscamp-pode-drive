#!/usr/bin/env bash
# 사람 모형 Gazebo 판 사슬(잠금 차례 1번, 사용자 12-10 저녁). 두 잠금(무거운 작업 · Gazebo)을 기다려 잡고
# 사슬이 끝날 때까지 쥔다. 1 빌드(이 작업 트리) -> 2 순수 시험 -> 3 헤드리스(test_ros_person_watch.py)
# -> CTL/GO 기다림(판 전 Codex 검토 확인) -> 4 Gazebo 판(run_person_gz.sh) -> 두 잠금을 놓는다.
# 1~3이 실패하거나 CTL/NO_GO가 생기면 4를 돌지 않는다. GO 뒤에도 지킬 경로가 빌드한 커밋과 같아야 4를 돈다.
#   go.sh CTL_DIR      (CTL_DIR: 사슬 기록 go.log · 빌드 · 시험 기록과 GO 파일 자리, 저장소 밖)
# 4의 칸 사이에 CTL/YIELD가 있으면 두 잠금을 놓고, 그 파일을 지우면 다시 잡아 이어 돈다(run_person_gz.sh yield_point).
# 환경 변수: HEAVY_LOCK(기본 ~/ros2camp/.heavy_run.lock), HEAVY_LOCKS(먼저 비는 칸을 잡을 잠금 파일들), PERSON_ENV(더 읽을 환경 스크립트, 집 PC는 wt/w6_env.sh),
#   BUILD(기본 ~/gg_build/person-model-gz), HEADLESS_DOMAIN(기본 143), GZ_DOMAIN(기본 97, 시뮬은 43~101만 받음)
# 끝 코드: 4의 끝 코드(run_person_gz.sh), 그 전에 멈추면 2 · 8 · 9 · 10(확인 판 실패)
set -u
unset YIELD_FILE  # 확인 판은 양보하지 않는다. 전체 판 앞에서만 넘긴다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
CTL=$(readlink -f "${1:?CTL_DIR}")
BUILD=${BUILD:-$HOME/gg_build/person-model-gz}
HD=${HEADLESS_DOMAIN:-143}
GD=${GZ_DOMAIN:-97}
mkdir -p "$CTL"
LOG=$CTL/go.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
LOCK_A=${HEAVY_LOCK:-$HOME/ros2camp/.heavy_run.lock}  # 집 PC 두 칸(12-11 19시): 칸 2는 .heavy_run.lock2
LOCK_B=$HOME/ros2camp/academy_1207_pm/gz.lock
# HEAVY_LOCKS="칸1 칸2"를 주면 먼저 비는 칸을 잡는다(집 PC 두 칸, 12-11 19시). 없으면 LOCK_A 하나를 줄 서서 기다린다
take_slot() {
  if [ -z "${HEAVY_LOCKS:-}" ]; then exec 8>>"$LOCK_A"; flock 8; return; fi
  local f
  while :; do
    for f in $HEAVY_LOCKS; do
      exec 8>>"$f"
      if flock -n 8; then LOCK_A=$f; return 0; fi
      exec 8>&-
    done
    sleep "${SLOT_POLL_S:-20}"
  done
}
say "두 잠금을 기다림(${HEAVY_LOCKS:-$LOCK_A})"
take_slot || { say "flock 실패"; exit 2; }
exec 9>>"$LOCK_B"
flock 9 || { say "flock 실패"; exit 2; }
say "LOCKS TAKEN $LOCK_A"
finish() { flock -u 8; flock -u 9; exec 8>&- 9>&-; say "LOCKS RELEASED ($1)"; exit "$2"; }
trap 'finish "신호로 끊김" 130' INT TERM

set +u
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/pinky_deps_ws/install/setup.bash" ] && source "$HOME/pinky_deps_ws/install/setup.bash"
if [ -n "${PERSON_ENV:-}" ]; then  # 집 PC: wt/w6_env.sh(ros2_deps_ws · ort_probe)
  source "$PERSON_ENV" || finish "PERSON_ENV $PERSON_ENV 읽기 실패" 2
fi
set -u
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
GUARD="pode sim tools interfaces"
changed() {  # 지킬 경로에 커밋 안 된 변경이 있거나 빌드한 커밋과 다르면 그 목록
  # shellcheck disable=SC2086
  { git -C "$ROOT" status --porcelain -- $GUARD; git -C "$ROOT" diff --name-only "$BUILT" HEAD -- $GUARD; } | head -5
}
BUILT=$(git -C "$ROOT" rev-parse HEAD)
[ -z "$(changed)" ] || finish "빌드 전 커밋 안 된 변경: $(changed | tr '\n' ' ')" 2

say "1 빌드 $(git -C "$ROOT" rev-parse --short HEAD) -> $BUILD"
( cd "$ROOT" && timeout 2400 nice -n 5 colcon build --base-paths . --build-base "$BUILD/build" \
    --install-base "$BUILD/install" \
    --packages-up-to fleet_gz_sim pode_fsm pode_timing_shim pode_delay_comp pode_plan_keep \
    --cmake-args -DBUILD_TESTING=OFF ) > "$CTL/build.log" 2>&1 || finish "빌드 실패, $CTL/build.log" 2
say "빌드 끝: $(grep -E 'Summary' "$CTL/build.log" | tail -1)"
set +u; source "$BUILD/install/setup.bash"; set -u

say "2 순수 시험"
( cd "$ROOT/pode/pode_fsm" && PYTHONPATH=$PWD:${PYTHONPATH:-} timeout 1200 python3 -m pytest -q \
    -p no:cacheprovider $(ls test/test_*.py | grep -v test_ros_) ) > "$CTL/test_fsm.log" 2>&1 \
  || finish "pode_fsm 순수 시험 실패, $CTL/test_fsm.log" 2
( cd "$ROOT" && PYTHONPATH=$ROOT/sim/fleet_gz_sim:$ROOT/tools:$ROOT/pode/pode_nav_config:$ROOT/pode/pode_nav_config/launch:${PYTHONPATH:-} \
    timeout 1200 python3 -m pytest -q -p no:cacheprovider \
    tools/test/test_person_model_gz.py tools/test/test_person_model_gz_crash.py \
    sim/fleet_gz_sim/test/test_launch_wiring.py \
    sim/fleet_gz_sim/test/test_one_pode_wiring.py sim/fleet_gz_sim/test/test_lidar_near.py \
    sim/fleet_gz_sim/test/test_cmd_response.py pode/pode_nav_config/test ) > "$CTL/test_sim.log" 2>&1 \
  || finish "sim · 도구 순수 시험 실패, $CTL/test_sim.log" 2
say "순수 시험 끝: fsm $(tail -1 "$CTL/test_fsm.log"), sim $(tail -1 "$CTL/test_sim.log")"

say "3 헤드리스(도메인 $HD)"
( cd "$ROOT/pode/pode_fsm" && ROS_DOMAIN_ID=$HD PYTHONPATH=$PWD:${PYTHONPATH:-} timeout 1200 \
    python3 -m pytest -q -p no:cacheprovider test/test_ros_person_watch.py ) > "$CTL/headless.log" 2>&1 \
  || finish "헤드리스 실패, $CTL/headless.log" 2
say "헤드리스 끝: $(tail -1 "$CTL/headless.log")"

say "검토 기다림: $CTL/GO 또는 $CTL/NO_GO"
while [ ! -e "$CTL/GO" ] && [ ! -e "$CTL/NO_GO" ]; do sleep 10; done
[ -e "$CTL/NO_GO" ] && finish "NO_GO: $(cat "$CTL/NO_GO")" 8
[ -z "$(changed)" ] || finish "빌드 뒤 코드가 바뀜($(changed | tr '\n' ' ')): go.sh를 다시 돌린다" 9
OUT=$ROOT/results/$(date +%F)/person_model_gz
say "GO: $(cat "$CTL/GO") (커밋 $(git -C "$ROOT" rev-parse --short HEAD)) -> $OUT"

# 짧은 확인 판: 장면 호출이 있는 두 칸을 2판씩. 판정할 수 없는 판(G0)이 하나라도 있으면 전체 판을 돌지 않는다
# p_leave의 G3 · G7은 base 평균이 있어야 판정되므로 base_nav_rpp 2판을 먼저 돈다(12-11 19:27 확인 판이 base 없이
# G3 "no base" 두 번으로 조기 종료되었다. 확인 판 결과는 판정에 넣지 않는다)
SMOKE=$OUT/../person_model_gz_check_$(date +%H%M)
SMOKE_CELLS="base_nav_rpp p_leave_rpp v_cut_rpp"
say "4a 확인 판($SMOKE_CELLS 2판씩) -> $SMOKE"
# shellcheck disable=SC2086
bash "$HERE/run_person_gz.sh" --domain "$GD" --out "$SMOKE" --trials 2 --only $SMOKE_CELLS
rc=$?
bad=$(PYTHONPATH=$HERE:${PYTHONPATH:-} python3 -c '
import sys
from pathlib import Path
import person_judge as pj
print("; ".join(pj.smoke_problems(Path(sys.argv[1]), sys.argv[2].split(), 2)))
' "$SMOKE" "$SMOKE_CELLS" 2>&1) || bad="check error: $bad"
# 판정 실패(1)는 판 수가 모자라 늘 나온다. 그 밖의 끝 코드(2 · 4 · 5 · 6)는 확인 판 실패
case $rc in 0|1) ;; *) bad="rc $rc ${bad}" ;; esac
[ -z "$bad" ] || finish "확인 판 실패(rc $rc): $bad, $SMOKE" 10
say "확인 판 통과(rc $rc, G0 0)"

say "4 Gazebo 판(도메인 $GD), 칸 사이 양보 파일 $CTL/YIELD"
export YIELD_FILE=$CTL/YIELD
bash "$HERE/run_person_gz.sh" --domain "$GD" --out "$OUT"
rc=$?
say "Gazebo 판 끝 rc $rc"
cp "$CTL"/go.log "$CTL"/test_*.log "$CTL"/headless.log "$OUT"/ 2>/dev/null
finish "모두 끝 (판 rc $rc)" "$rc"
