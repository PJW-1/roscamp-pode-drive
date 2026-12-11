#!/usr/bin/env bash
# 사람 모형 · 카트 Gazebo 판(docs/person_model_gz_criteria_2026-12-10.md). 칸마다 one_pode를 한 번 띄우고
# person_run.py가 그 칸의 판을 이어 돈다. 끝나면 person_judge.py로 판정한다.
# 무거운 작업 잠금은 부르는 사람이 잡는다(이 스크립트는 잡지 않는다).
#   run_person_gz.sh --domain 96~99 [--out DIR] [--mppi-overrides FILE] [--only 칸|장면 ...] [--dry-run]
#   --out             결과 위(기본 <저장소>/results/<오늘>/person_model_gz). 칸은 DIR/<칸>/
#   --mppi-overrides  MPPI 칸 nav_overrides(기본 sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml)
#   --only            이 칸 id나 장면 이름만(예: --only base p_stay_rpp)
#   --dry-run         칸 · 판 수 · 명령만 출력하고 아무것도 띄우지 않는다
#   --trials N        칸마다 판 수를 N으로(짧은 확인 판용, 판정은 기록만 본다)
# 종료 코드: 0 모두 돌고 판정 통과, 1 판정 실패, 2 인자 · 준비 잘못, 4 같은 칸이 두 번 못 끝남, 5 실물 토픽 보임,
#   6 같은 기준이 한 칸에서 두 판 실패해 멈춤(사용자 규칙, 그때까지 판정을 남김)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
DOMAIN="" OUT="" DRY=0 ONLY=() TRIALS=""
OVR=$REPO/sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml
while [ $# -gt 0 ]; do
  case $1 in
    --domain) DOMAIN=$2; shift 2 ;;
    --out) OUT=$2; shift 2 ;;
    --mppi-overrides) OVR=$2; shift 2 ;;
    --dry-run) DRY=1; shift ;;
    --trials) TRIALS=$2; shift 2 ;;
    --only) shift; while [ $# -gt 0 ] && [ "${1#--}" = "$1" ]; do ONLY+=("$1"); shift; done ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done
# 시뮬 launch(isolation.py)는 43~101만 받는다. 그 안에서 다른 세션이 쓰지 않는 96~99를 이 판이 쓴다
case $DOMAIN in 9[6-9]) ;; *) echo "--domain must be 96~99, got '$DOMAIN'" >&2; exit 2 ;; esac
OUT=${OUT:-$REPO/results/$(date +%F)/person_model_gz}
case $OVR in /*) ;; *) OVR=$PWD/$OVR ;; esac
ROBOT=pode1

# ---- 칸 목록(차례 · 판 수 · launch 인자는 person_cells.py 한 곳) ----
mapfile -t CELLS < <(python3 "$HERE/person_cells.py" --mppi-overrides "$OVR" --only "${ONLY[@]}")
[ ${#CELLS[@]} -gt 0 ] || { echo "no cells" >&2; exit 2; }
case $TRIALS in "") ;; 0*|*[!0-9]*) echo "--trials must be a positive number" >&2; exit 2 ;; *)
  for i in "${!CELLS[@]}"; do read -r c _ rest <<< "${CELLS[$i]}"; CELLS[$i]="$c $TRIALS $rest"; done ;; esac
if [ $DRY = 1 ]; then
  echo "dry run: domain $DOMAIN out $OUT mppi-overrides $OVR"
  for line in "${CELLS[@]}"; do
    read -r cell trials scene leg ctl args <<< "$line"
    echo "cell $cell trials $trials scene $scene leg $leg controller $ctl"
    echo "  ros2 launch fleet_gz_sim one_pode.launch.py $args"
    echo "  python3 $HERE/person_run.py --cell $cell --out $OUT --trials $trials"
  done
  echo "  python3 $HERE/person_judge.py $OUT"
  echo "cells ${#CELLS[@]}"
  exit 0
fi

# ---- 같은 실패 두 번으로 멈춘 결과 위에서는 다시 돌지 않는다(보고가 먼저) ----
for f in "$OUT"/*/EARLY_STOP; do
  [ -e "$f" ] || continue
  if head -1 "$f" | grep -q "^same failure twice"; then
    echo "$(dirname "$f"): $(head -1 "$f"): stopped all before, report first (new --out to run again)" >&2
    python3 "$HERE/person_judge.py" "$OUT" --partial | tee -a "$OUT/run.log" >&2  # 보고가 빠졌을 때를 위해 판정을 다시 남긴다
    exit 6
  fi
done

# ---- 환경: 이 PC 안, 디스커버리 서버 없음, NVIDIA 렌더 ----
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE \
  FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS ROS_STATIC_PEERS
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER MESA_LOADER_DRIVER_OVERRIDE
if [ -e /dev/dxg ]; then  # WSL(집 PC): GPU를 d3d12로 쓴다(12-08 gz1.sh · rotate_safe simenv.sh와 같음)
  export GALLIUM_DRIVER=d3d12
  unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME
else  # 리눅스 NVIDIA(학원 PC)
  export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
fi
export PERSON_GZ_RUN=$$ GZ_PARTITION=person_gz_$$
mkdir -p "$OUT"
LOG=$OUT/run.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
say "render: GALLIUM_DRIVER=${GALLIUM_DRIVER:-} GLX_VENDOR=${__GLX_VENDOR_LIBRARY_NAME:-}"

# ---- 준비 검사 ----
command -v ros2 > /dev/null || { echo "ros2 not found: source ROS and the workspace install" >&2; exit 2; }
SHARE=$(ros2 pkg prefix fleet_gz_sim)/share/fleet_gz_sim/launch/one_pode.launch.py
for a in lidar_near_filter fsm_person_watch fsm_person_resume_straight vision_detections; do
  grep -q "\"$a\"" "$SHARE" || { echo "installed one_pode.launch.py has no $a: rebuild fleet_gz_sim" >&2; exit 2; }
done
if printf '%s\n' "${CELLS[@]}" | awk '$5 == "mppi"' | grep -q .; then
  # MPPI 칸: overrides 파일, 그 플러그인 패키지, exp/mppi-v2의 응답 흉내 인자가 install에 있어야 한다
  [ -f "$OVR" ] || { echo "MPPI cells refused: no overrides file $OVR" >&2; exit 2; }
  for a in cmd_response sim_angular_accel sim_odom_hz fsm_controller_id mppi_auto; do
    grep -q "\"$a\"" "$SHARE" || { echo "MPPI cells refused: installed one_pode.launch.py has no $a (exp/mppi-v2 pieces not built); use --only with rpp cells" >&2; exit 2; }
  done
  ros2 pkg prefix pode_delay_comp > /dev/null 2>&1 || { echo "MPPI cells refused: pode_delay_comp is not installed" >&2; exit 2; }
fi
domain_free() {  # 판 시작 전과 양보에서 돌아온 뒤에 본다
  local others
  others=$(timeout 20 ros2 topic list 2>/dev/null | grep -vxE '/rosout|/parameter_events' || true)
  [ -z "$others" ] || { echo "domain $DOMAIN already has topics (real robot or another run?), stop:" >&2; echo "$others" | head >&2; exit 5; }
}
domain_free

say "person_gz $$ domain $DOMAIN out $OUT repo $(git -C "$REPO" rev-parse --short HEAD) $(git -C "$REPO" rev-parse --abbrev-ref HEAD)"
say "mppi overrides $OVR"
{ nvidia-smi --query-gpu=name,driver_version --format=csv 2>&1
  env | grep -E '^(LIBGL|GALLIUM|MESA|__GLX|__NV|GZ_|ROS_|RMW)' | sort; free -m; } >> "$LOG"

# ---- 내가 띄운 것만 끈다(PID · 프로세스 묶음) ----
LAUNCH=""
stop_launch() {
  [ -n "$LAUNCH" ] || return 0
  if kill -0 "$LAUNCH" 2>/dev/null; then
    kill -INT -- "-$LAUNCH" 2>/dev/null
    for _ in $(seq 30); do kill -0 "$LAUNCH" 2>/dev/null || break; sleep 1; done
    kill -KILL -- "-$LAUNCH" 2>/dev/null
  fi
  wait "$LAUNCH" 2>/dev/null
  LAUNCH=""
}
trap 'stop_launch' EXIT
trap 'exit 130' INT TERM

nav_up() {
  for _ in $(seq 90); do
    kill -0 "$LAUNCH" 2>/dev/null || return 1
    timeout 10 ros2 lifecycle get /$ROBOT/bt_navigator 2>/dev/null | grep -q "^active" && return 0
    sleep 2
  done
  return 1
}

run_cell() {  # 칸 판수 인자... ; 반환 = person_run 종료 코드(2 = 준비 실패)
  local cell=$1 trials=$2; shift 2
  local d=$OUT/$cell rc
  mkdir -p "$d"
  say "$cell launch: ros2 launch fleet_gz_sim one_pode.launch.py $*"
  ( cd "$d" && exec setsid ros2 launch fleet_gz_sim one_pode.launch.py "$@" > "$d/launch.out" 2>&1 ) &
  LAUNCH=$!
  if ! nav_up; then say "$cell: Nav2 did not come up, see $d/launch.out"; stop_launch; return 2; fi
  sleep 5
  python3 "$HERE/person_run.py" --cell "$cell" --out "$OUT" --trials "$trials" > "$d/run.out" 2>&1
  rc=$?
  say "$cell: person_run exit $rc, $(tail -1 "$d/run.out")"
  stop_launch
  return $rc
}

# 칸 사이 양보(집 PC 잠금 순서, 사용자 12-11 19시): YIELD_FILE이 있으면 부른 쪽(go.sh)이 잡은 잠금(fd 8 · 9)을
# 놓고, 그 파일이 없어질 때까지 기다린 뒤 다시 잡는다. 돌고 있는 칸은 끊지 않고 칸이 끝난 사이에만 놓는다.
# 잠금을 다시 잡는 사이에 파일이 또 생기면 다시 놓는다. 돌아온 뒤 도메인이 비었는지 다시 본다.
yield_point() {
  [ -n "${YIELD_FILE:-}" ] || return 0
  local yielded=0
  while [ -e "$YIELD_FILE" ]; do
    yielded=1
    flock -u 9; flock -u 8
    say "YIELD: locks released ($YIELD_FILE)"
    while [ -e "$YIELD_FILE" ]; do sleep "${YIELD_POLL_S:-10}"; done
    say "YIELD over: waiting for the locks"
    flock 8 && flock 9 || { say "flock failed after yield"; exit 2; }
    say "YIELD over: locks taken again"
  done
  [ "$yielded" = 0 ] || domain_free
}

for line in "${CELLS[@]}"; do
  read -r cell trials scene leg ctl args <<< "$line"
  yield_point  # 양보한 사이에 바뀐 칸 상태를 아래에서 다시 보도록 먼저 부른다
  [ -e "$OUT/$cell/DONE" ] && { say "$cell already done, skip"; continue; }
  [ -e "$OUT/$cell/EARLY_STOP" ] && { say "$cell stopped early before, skip"; continue; }
  tries=0
  while :; do
    [ -d "$OUT/$cell" ] && [ -n "$(ls -A "$OUT/$cell" 2>/dev/null)" ] && \
      mv "$OUT/$cell" "$OUT/aborted_${cell}_$(date +%H%M%S)"
    # shellcheck disable=SC2086  # 인자는 person_cells.py가 공백 없이 만든다
    run_cell "$cell" "$trials" $args; rc=$?
    case $rc in
      0) touch "$OUT/$cell/DONE"; break ;;
      3) say "$cell: early stop ($(head -1 "$OUT/$cell/EARLY_STOP")), next cell"; break ;;
      6) say "$cell: $(head -1 "$OUT/$cell/EARLY_STOP"): stop all and report"
         python3 "$HERE/person_judge.py" "$OUT" --partial | tee -a "$LOG"; exit 6 ;;
    esac
    tries=$((tries + 1))
    [ $tries -ge 2 ] && { say "$cell did not finish twice (rc $rc): stop"; exit 4; }
    say "$cell did not finish (rc $rc), once more"
  done
done
say "all cells done"
python3 "$HERE/person_judge.py" "$OUT" ${ONLY[0]:+--partial} | tee -a "$LOG"
exit "${PIPESTATUS[0]}"
