#!/usr/bin/env bash
# MPPI A3 · RPP 실물 칸 판(pode2). 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓은 뒤 PC에서:  MPPI_A3=f run_a3.sh
# 바탕: 12-03 run_g.sh(c2ee1dc3). 디스커버리 서버가 PC에서 먼저 돌아야 한다.
# 칸 = controller(RPP, MPPI) × 전역 계획기(NavFn, Lattice). 순서는 고정(사용자 지시):
#   CELLS=navfn: rpp_navfn, mppi_navfn | lattice: rpp_lattice, mppi_lattice | all: 넷 다(NavFn 먼저)
#   또는 칸 하나: rpp_navfn | mppi_navfn | rpp_lattice | mppi_lattice
# 온도 확인(70 °C 넘으면 끝 코드 2) → 판 bag · CPU 기록 → 계획기마다 한 번 띄움
# → 자리 잡기(RPP, P-1 → O_OUT) → 칸마다 [온도 · 변수 확인 → 묶음 3개]. 한 묶음(controller C) =
#   C: O_OUT → E-3 (trip), E-3 → Q2 (cart) | RPP: Q2 → E-3 (return, 판정 밖) | C: E-3 → O_OUT (trip)
# all: NavFn 칸 뒤 RPP로 P-1에 돌아가 PAUSE → stop.sh → Lattice로 다시 띄움(bag · CPU 기록은 이어 감)
# controller는 로봇이 멈춘 동안 /<ns>/controller_selector로 고른다.
# 칸이 도는 동안 로봇 ssh를 하지 않는다(칸 사이 · 띄울 때 · 정리 때만, ControlMaster 연결 하나를 다시 쓴다).
# 끝나면(실패 · Ctrl+C 포함) RPP로 되돌리고 Nav2 PAUSE → stop.sh → CPU 기록 · bag 끔 → 가져오기.
# ORDER=abba: 한 launch에서 두 칸을 묶음마다 번갈아(MPPI RPP, RPP MPPI, ...). 기본 seq는 칸마다 묶음을 몰아서
# 다르게: TAG=.. RVIZ=0 BLOCKS=n(칸마다 앞 n묶음) DRY=1(명령만 출력) DRY_TEMP=72.5(DRY · PC_SIM의 가짜 온도)
#   TEMP_POLL_S=30(칸 사이 식기 기다림 간격) FETCH_DIR=<가져올 폴더>
#   WAIT_GO=1: 첫 launch가 IDLE이 된 뒤 runs/go_<TAG> 파일이 생길 때까지 goal을 보내지 않는다(카트 신호)
#   BAG_COSTMAP=1: 판 bag에 전역 · 지역 costmap을 더한다(기록만)
# PC_SIM=1: 로봇 명령은 출력만, PC 명령은 실제로 보낸다(PC Gazebo 스택용, CELLS=all 안 됨). OUT_DIR=<기록 폴더> 필요
set -uo pipefail
R=${ROBOT_HOST:-pinky@192.168.0.201}
NS=${NS:-pode2}
V=${MPPI_A3:-}
[[ $V == f || $V == e ]] || { echo "bad MPPI_A3: '${V}' (f|e)"; exit 2; }
CELLS=${CELLS:-navfn}
case $CELLS in
  navfn) LAUNCHES=(navfn); WANT="rpp_navfn mppi_navfn" ;;
  lattice) LAUNCHES=(lattice); WANT="rpp_lattice mppi_lattice" ;;
  all) LAUNCHES=(navfn lattice); WANT="rpp_navfn mppi_navfn rpp_lattice mppi_lattice" ;;
  rpp_navfn|mppi_navfn) LAUNCHES=(navfn); WANT=$CELLS ;;
  rpp_lattice|mppi_lattice) LAUNCHES=(lattice); WANT=$CELLS ;;
  *) echo "bad CELLS: $CELLS (navfn|lattice|all|rpp_navfn|mppi_navfn|rpp_lattice|mppi_lattice)"; exit 2 ;;
esac
ORDER=${ORDER-seq}
# START=O_OUT: 앞 판이 O_OUT에서 끝난 로봇을 그 자리(E-3에서 온 방향)에서 띄우고 자리 잡기 구간을 뺀다
START=${START-P-1}
[[ $START == P-1 || $START == O_OUT ]] || { echo "bad START: '$START' (P-1|O_OUT)"; exit 2; }
[[ $ORDER == seq || $ORDER == abba ]] || { echo "bad ORDER: '$ORDER' (seq|abba)"; exit 2; }
WAIT_GO=${WAIT_GO-0}
[[ $WAIT_GO == [01] ]] || { echo "bad WAIT_GO: '$WAIT_GO' (0|1)"; exit 2; }
BAG_COSTMAP=${BAG_COSTMAP-0}
[[ $BAG_COSTMAP == [01] ]] || { echo "bad BAG_COSTMAP: '$BAG_COSTMAP' (0|1)"; exit 2; }
TAG=${TAG:-1210_${CELLS}_a3$V}
# 실행 번호: 표식에 적어 실행서 7.5.4가 이번 실행의 표식인지 가린다(비면 지금 시각)
RUN_ID=${RUN_ID-$(date +%s%N)}
DRY=${DRY:-0}
PC_SIM=${PC_SIM:-0}
RVIZ=${RVIZ:-1}
BLOCKS=${BLOCKS:-3}
DRY_TEMP=${DRY_TEMP:-50.0}
SPEED=${SPEED:-0.12}
TEMP_POLL_S=${TEMP_POLL_S:-30}
# 시작 · 칸 사이 온도 문턱. Pi 4가 스스로 늦추는 80 °C는 넘기지 않는다
TEMP_MAX=${TEMP_MAX-70.0}
[[ $TEMP_MAX =~ ^[0-9]+(\.[0-9]+)?$ ]] && awk -v m="$TEMP_MAX" 'BEGIN { exit !(m <= 80) }' \
  || { echo "bad TEMP_MAX: '$TEMP_MAX' (숫자, 80 이하)"; exit 2; }
LEG_TIMEOUT_S=120
here=$(dirname "$(readlink -f "$0")")
plan=$(dirname "$here")
REPO=$(cd "$here/../../../.." && pwd)
out=${FETCH_DIR:-$plan/robot}
runs=${OUT_DIR:-$plan/runs}
[ "$PC_SIM" = 1 ] && { runs=${OUT_DIR:?PC_SIM=1 needs OUT_DIR}; RVIZ=0; }
log="$runs/run_$TAG.log"
legs="$runs/legs_$TAG.csv"
params="$runs/params_$TAG.csv"
go="$runs/go_$TAG"  # 카트 신호 파일(WAIT_GO=1)
# 시작 판정 표식(실행서 7.5.4), 띄움마다: IDLE을 본 시각, 이 판에서 가져온 새 launch 로그 경로
mark() { echo "$runs/$1_${TAG}_$2.txt"; }

if [ "$V" = f ]; then BLK=FollowPathMPPI_G_settle_A3_e_f; MAX_ACC=3.2; else BLK=FollowPathMPPI_G_settle_A3_e; MAX_ACC=2.0; fi
RPP=FollowPathGoal
MPPI_CTLS=("$BLK")
declare -A LAUNCH_ENV=([navfn]="MPPI_A3=$V"
  [lattice]="MPPI_A3=$V PLANNER=lattice LATTICE_PRIM=r005 LATTICE_AE=off GLOBAL_FOOTPRINT=poly GLOBAL_PAD=0.01")
declare -A PLANNER=([navfn]=nav2_navfn_planner::NavfnPlanner [lattice]=nav2_smac_planner::SmacPlannerLattice)
LATTICE_FILE=params/lattice/diff_r005_res0025.json
# 자리(map, m). yaw: 도 또는 dir(지난 자리 → 이 자리 방향, run_g.sh와 같다)
declare -A PX=([P-1]=0.12 [O_OUT]=0.18 [E-3]=0.64 [Q2]=1.66)
declare -A PY=([P-1]=0.10 [O_OUT]=0.62 [E-3]=0.24 [Q2]=0.15)
declare -A PYAW=([P-1]=90 [O_OUT]=dir [E-3]=90 [Q2]=0)

[[ $DRY == 0 || $DRY == 1 ]] || { echo "bad DRY: $DRY"; exit 2; }
[[ $PC_SIM == 0 || $PC_SIM == 1 ]] || { echo "bad PC_SIM: $PC_SIM"; exit 2; }
[[ $DRY == 1 && $PC_SIM == 1 ]] && { echo "DRY=1 and PC_SIM=1 do not go together"; exit 2; }
[[ $PC_SIM == 1 && $CELLS == all ]] && { echo "PC_SIM=1 cannot restart the PC stack: CELLS=navfn or lattice"; exit 2; }
[[ $BLOCKS =~ ^[0-9]+$ ]] && (( BLOCKS >= 1 && BLOCKS <= 3 )) || { echo "bad BLOCKS: $BLOCKS"; exit 2; }
[[ $NS =~ ^[a-z_][a-z0-9_]*$ ]] || { echo "bad NS: $NS"; exit 2; }
[[ $RVIZ == 0 || $RVIZ == 1 ]] || { echo "bad RVIZ: $RVIZ"; exit 2; }
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
[[ $RUN_ID =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad RUN_ID: $RUN_ID"; exit 2; }
[[ $DRY_TEMP =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "bad DRY_TEMP: $DRY_TEMP"; exit 2; }
[[ $SPEED =~ ^[0-9]*\.?[0-9]+$ ]] || { echo "bad SPEED: $SPEED"; exit 2; }
[[ $TEMP_POLL_S =~ ^[0-9]*\.?[0-9]+$ ]] || { echo "bad TEMP_POLL_S: $TEMP_POLL_S"; exit 2; }
dry() { [ "$DRY" = 1 ]; }
sim() { [ "$PC_SIM" = 1 ]; }

# 미리 돌리기는 파일을 쓰지 않고 화면에만 낸다
say() { if dry || [ ! -d "$runs" ]; then echo "$*"; else echo "$(date +%T) $*" | tee -a "$log"; fi; }
die() { say "멈춤: $*"; exit 1; }
# 지켜보기들을 한꺼번에 끝낸다: 이 셸이 띄워 아직 도는 것에만 INT를 보내고,
# 3 s 안에 안 끝난 것은 timeout의 자식(ros2 topic echo)부터 KILL한다
stop_watches() {
  local p left
  for p in "$@"; do [[ " $(jobs -pr | tr '\n' ' ') " == *" $p "* ]] && kill -INT "$p" 2> /dev/null; done
  for _ in $(seq 30); do
    left=0
    for p in "$@"; do [[ " $(jobs -pr | tr '\n' ' ') " == *" $p "* ]] && left=1; done
    [ "$left" = 0 ] && break
    sleep 0.1
  done
  for p in "$@"; do
    if [[ " $(jobs -pr | tr '\n' ' ') " == *" $p "* ]]; then
      pkill -KILL -P "$p" 2> /dev/null; kill -KILL "$p" 2> /dev/null
    fi
    wait "$p" 2> /dev/null
  done
}
# 원격 명령: ControlMaster 연결 하나를 다시 쓴다. 미리 돌리기 · PC_SIM은 출력만
cm_dir=
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
open_master() {
  dry || sim && return 0
  cm_dir=$(mktemp -d) || return 1
  SSH_OPTS+=(-o "ControlPath=$cm_dir/cm" -o ControlMaster=no)
  ssh "${SSH_OPTS[@]/ControlMaster=no/ControlMaster=yes}" -fN "$R" < /dev/null > /dev/null 2>&1
}
close_master() {
  [ -n "$cm_dir" ] || return 0
  ssh "${SSH_OPTS[@]}" -O exit "$R" > /dev/null 2>&1
  rm -rf -- "$cm_dir"; cm_dir=
}
rs() {
  if dry || sim; then echo "[robot] $1"; return 0; fi
  ssh "${SSH_OPTS[@]}" "$R" "cd ~/nav2fleet_real || exit 1; $1"
}
# PC 명령. 미리 돌리기는 출력만
pc() {
  if dry; then echo "[pc] $*"; return 0; fi
  "$@"
}
quiet() {
  if dry; then echo "[pc] $*"; return 0; fi
  "$@" > /dev/null
}
pause() { dry || sleep "$1"; }
# 로봇의 가장 새 launch 로그 이름 → $newest. 미리 돌리기 · PC_SIM은 $1을 이름으로 쓴다
newest=
newest_launch() {
  if dry || sim; then echo "[robot] ls -t logs/launch_*.log 2> /dev/null | head -1"; newest=$1; return 0; fi
  newest=$(rs 'ls -t logs/launch_*.log 2> /dev/null | head -1')
}
pause_nav2() {
  quiet timeout 30 ros2 service call "/$NS/lifecycle_manager_navigation/manage_nodes" \
    nav2_msgs/srv/ManageLifecycleNodes "{command: 1}" || say "PAUSE 실패: 요약 줄이 없을 수 있다"
}

# ---- 끝낼 때 (Ctrl+C, 실패 포함) ----
started=0
cur_L=          # 지금 떠 있는 계획기(없으면 빈칸)
launched_L=()   # 이 판에서 start.sh를 부른 계획기
declare -A launch_before=() launch_after=()
fetch_launch() {  # 계획기 L의 새 launch 로그를 따로 가져와, 이 판 것이 확실할 때만 표식
  local L=$1 name=${launch_after[$1]:-} dst fresh=0 fetched=0
  if [ -z "$name" ] || [ "$name" = "${launch_before[$L]:-}" ]; then
    say "!!! $L: 이 판의 새 launch 로그가 없다(start.sh 전에 멈췄거나 이름을 못 읽음). 시작 판정은 손으로 한다 !!!"
    return
  fi
  dst="$out/$(basename "$name")"
  dry || [ -e "$dst" ] || fresh=1
  # 같은 이름의 PC 파일이 이미 있으면 덮어쓰지 않는다
  if dry || [ "$fresh" = 1 ]; then
    pc setsid -w scp -q "${SSH_OPTS[@]}" "$R:nav2fleet_real/$name" "$out/" && fetched=1
  fi
  dry && return
  if [ "$fresh" = 1 ] && [ "$fetched" = 1 ] && [ -s "$dst" ]; then
    echo "$RUN_ID $dst" > "$(mark launch "$L")"
    say "가져온 $L launch 로그: $dst"
  else
    say "!!! $L: launch 로그를 새로 가져오지 못했다($dst). 시작 판정은 손으로 한다 !!!"
  fi
}
cleanup() {
  trap - EXIT
  trap '' INT TERM
  if [ $started != 1 ]; then close_master; return; fi
  dry || echo "정리 중에는 Ctrl+C가 듣지 않는다"
  say "== 내리는 중: RPP로 되돌리고 Nav2 PAUSE(요약 줄), 스택 정지"
  quiet timeout 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local \
    --qos-reliability reliable "/$NS/controller_selector" std_msgs/msg/String "{data: $RPP}"
  pause_nav2
  pause 3
  if sim; then
    rs './stop.sh'; rs "./bag_record.sh stop"
    say "PC_SIM: 스택 · bag 정지는 PC 쪽에서 한다"
    return
  fi
  rs './stop.sh' 2>&1 | { dry && cat || tee -a "$log"; }
  if [ "${PIPESTATUS[0]}" != 0 ]; then
    say "stop.sh가 실패했다. 한 번 더 내린다"; rs './stop.sh' 2>&1 | tee -a "$log"
    [ "${PIPESTATUS[0]}" = 0 ] || say "!!! 로봇에 launch 프로세스가 남았을 수 있다. 로봇을 들고 ssh로 확인한다 !!!"
  fi
  rs "[ -s logs/cpu_$TAG.pid ] || exit 0; pid=\$(cat logs/cpu_$TAG.pid); kill -INT \$pid 2> /dev/null
      for _ in \$(seq 20); do kill -0 \$pid 2> /dev/null || exit 0; sleep 0.5; done; kill -TERM \$pid"
  rs './bag_record.sh stop'
  say "throttle 끝: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"
  if [ -n "$cur_L" ]; then
    newest_launch "logs/launch_$cur_L.log" && launch_after[$cur_L]=$newest \
      || say "!!! $cur_L launch 로그 이름을 읽지 못했다 !!!"
  fi
  pc mkdir -p "$out"
  pc setsid -w scp -q "${SSH_OPTS[@]}" -r "$R:nav2fleet_real/bags/$TAG" "$out/"
  pc setsid -w scp -q "${SSH_OPTS[@]}" "$R:nav2fleet_real/logs/cpu_$TAG.*" "$R:nav2fleet_real/logs/bag_$TAG*.log" "$out/"
  local L
  for L in "${launched_L[@]}"; do fetch_launch "$L"; done
  close_master
  say "가져온 곳: $out"
  say "== 기록만(판정 밖, criteria.md): $BLK 계산 시간"
  pc python3 "$REPO/tools/mppi_timing/timing_report.py" --bag "$out/$TAG" --controller "$BLK"
}
trap cleanup EXIT
trap 'say "Ctrl+C"; exit 130' INT TERM

# ---- 시작 전 확인: 맨 처음 온도. 넘으면 아무것도 띄우지 않고 2 ----
if ! dry && ! sim; then
  for f in "$out/$TAG" "$legs" "$params" "$(mark idle navfn)" "$(mark idle lattice)" \
    "$(mark launch navfn)" "$(mark launch lattice)"; do
    [ ! -e "$f" ] || die "PC에 $f가 이미 있다. TAG를 바꾼다"
  done
  [ "$WAIT_GO" = 0 ] || [ ! -e "$go" ] || die "PC에 $go가 이미 있다(옛 카트 신호). TAG를 바꾼다"
  mkdir -p "$runs"
fi
if sim; then
  for f in "$legs" "$params"; do [ ! -e "$f" ] || die "$f가 이미 있다. TAG를 바꾼다"; done
  [ "$WAIT_GO" = 0 ] || [ ! -e "$go" ] || die "$go가 이미 있다(옛 카트 신호). TAG를 바꾼다"
  mkdir -p "$runs"
fi
open_master || die "로봇 $R에 ssh가 안 된다"
if dry || sim; then
  echo "[robot] vcgencmd measure_temp"; temp_raw="temp=$DRY_TEMP'C"
else
  temp_raw=$(rs 'vcgencmd measure_temp') || die "로봇 온도를 읽지 못했다(ssh?)"
fi
temp=$(sed -n "s/.*temp=\([0-9.]*\).*/\1/p" <<<"$temp_raw" | head -1)
[ -n "$temp" ] || die "로봇 온도를 읽지 못했다: $temp_raw"
if ! awk -v t="$temp" -v m="$TEMP_MAX" 'BEGIN { exit !(t <= m) }'; then
  say "멈춤: 시작 온도 $temp °C가 $TEMP_MAX °C를 넘는다. 식힌 뒤 다시 돈다"
  exit 2
fi
say "시작 온도: $temp °C"

LEGS_HEAD="tag,idx,cell,planner,ctl,kind,from,to,cli_s,status,compute_ms"
PARAMS_HEAD="run_id,cell,node,param,value,ok"
if sim; then
  echo "$LEGS_HEAD" > "$legs"; echo "$PARAMS_HEAD" > "$params"
elif ! dry; then
  ss -lun | grep -q ':11811 ' || die "PC 디스커버리 서버(11811)가 없다. tools/real_pode/discovery_server.sh 먼저"
  rs '[ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null' && die "로봇에서 launch가 이미 돈다(stop.sh 먼저)"
  rs "[ ! -e bags/$TAG ]" || die "로봇에 bags/$TAG가 이미 있다. TAG를 바꾼다"
  SUPER=1 source "$REPO/tools/real_pode/pc_env.sh" || die "pc_env.sh"
  [ "${ROS_DOMAIN_ID:-}" = 6 ] || die "ROS_DOMAIN_ID가 6이 아니다(${ROS_DOMAIN_ID:-없음})"
  echo "$LEGS_HEAD" > "$legs"; echo "$PARAMS_HEAD" > "$params"
fi
say "== $TAG 시작: $NS 속도 $SPEED, MPPI_A3=$V ($BLK), CELLS=$CELLS, 칸마다 묶음 $BLOCKS개 (DRY=$DRY), 실행 번호 $RUN_ID"
dry || sim || say "로봇 코드: $(rs 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')"
say "throttle 시작: $(rs 'vcgencmd get_throttled' | tr '\n' ' ')"

# ---- controller 고르기: 로봇이 멈춘 동안에만. 남는 메시지(transient_local)를 BT가 다음 goal에서 읽는다 ----
select_ctl() {
  say "고름: $1"
  quiet timeout 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local \
    --qos-reliability reliable "/$NS/controller_selector" std_msgs/msg/String "{data: $1}" \
    || die "controller_selector에 $1을 보내지 못했다"
  pause 2
}

# ---- 한 다리: goal을 보내고, 그동안 MPPI compute_ms를 지켜 고른 controller가 돌았는지 본다 ----
idx=0
quat() {  # yaw(도 또는 dir) 시작x 시작y 끝x 끝y
  python3 -c "import math,sys
y=sys.argv[1]
a=math.atan2(float(sys.argv[5])-float(sys.argv[3]),float(sys.argv[4])-float(sys.argv[2])) if y=='dir' else math.radians(float(y))
print(round(math.sin(a/2),6), round(math.cos(a/2),6))" "$@"
}
leg() {  # 칸 계획기 controller kind 출발 도착
  local cell=$1 L=$2 ctl=$3 kind=$4 from=$5 to=$6 qz qw t0 t1 res st secs watch=ok c
  local fx=${PX[$from]} fy=${PY[$from]} tx=${PX[$to]} ty=${PY[$to]}
  read -r qz qw < <(quat "${PYAW[$to]}" "$fx" "$fy" "$tx" "$ty")
  [ -n "${qw:-}" ] || die "quaternion failed"
  local goal="{pose: {header: {frame_id: map}, pose: {position: {x: $tx, y: $ty}, orientation: {z: $qz, w: $qw}}}}"
  say "구간 $idx 칸 $cell $L $ctl $kind $from -> $to ($tx, $ty)"
  if dry; then
    for c in "${MPPI_CTLS[@]}"; do echo "[pc] 지켜봄: ros2 topic echo --once /$NS/$c/compute_ms std_msgs/msg/Float32"; done
    echo "[pc] timeout --foreground -s INT -k 10 $LEG_TIMEOUT_S ros2 action send_goal /$NS/navigate_to_pose nav2_msgs/action/NavigateToPose \"$goal\""
    idx=$((idx + 1)); return 0
  fi
  local tmp pids try=1
  while :; do
    tmp=$(mktemp -d); pids=(); watch=ok
    for c in "${MPPI_CTLS[@]}"; do
      # --foreground: 스크립트 그룹에 남아 바깥 신호가 닿게
      timeout --foreground -s INT $((LEG_TIMEOUT_S + 30)) ros2 topic echo --once "/$NS/$c/compute_ms" std_msgs/msg/Float32 \
        > "$tmp/$c" 2>&1 &
      pids+=($!)
    done
    t0=$(date +%s.%N)
    res=$(timeout --foreground -s INT -k 10 "$LEG_TIMEOUT_S" ros2 action send_goal "/$NS/navigate_to_pose" \
      nav2_msgs/action/NavigateToPose "$goal" 2>&1)
    t1=$(date +%s.%N)
    st=$(sed -n 's/.*Goal finished with status: \([A-Z_]*\).*/\1/p' <<<"$res" | tail -1)
    [ -n "$st" ] || st=$(grep -q rejected <<<"$res" && echo REJECTED || echo NO_RESULT)
    secs=$(printf '%.1f' "$(echo "$t1 - $t0" | bc)")
    stop_watches "${pids[@]}"
    # MPPI 다리는 MPPI compute_ms가 와야 하고, RPP 다리는 오지 않아야 한다
    for c in "${MPPI_CTLS[@]}"; do
      if grep -q "data:" "$tmp/$c"; then [ "$c" = "$ctl" ] || watch="extra:$c"
      elif [ "$c" = "$ctl" ]; then watch="missing:$c"; fi
    done
    rm -rf -- "$tmp"
    known_ids+=" $(sed -n 's/.*Goal accepted with ID: \([0-9a-f]*\).*/\1/p' <<<"$res" | head -1)"
    # goal 응답이 없으면 로봇이 시작하지 않은 goal이다(12-10 기본 주행 구간 1: 응답 보내기 시간 초과).
    # 로봇에 실행 중 goal이 없을 때만 한 번 다시 보낸다
    if [ $try = 1 ] && [ "$st" = NO_RESULT ] && ! grep -q -e "Goal accepted" -e "Goal finished" <<<"$res"; then
      if safe_to_resend; then
        say "구간 $idx: goal 응답이 없어 로봇이 시작하지 않았다. 한 번 다시 보낸다"
        echo "$idx" >> "$runs/resent_$TAG.txt"
        try=2; continue
      fi
      say "구간 $idx: goal 응답이 없고 로봇에 실행 중이거나 모르는 goal이 있다(또는 확인하지 못했다). 다시 보내지 않는다"
    fi
    break
  done
  echo "$TAG,$idx,$cell,$L,$ctl,$kind,$from,$to,$secs,$st,$watch" >> "$legs"
  say "구간 $idx 끝: $secs s $st (compute_ms 확인 $watch)"
  idx=$((idx + 1))
  [ "$st" = SUCCEEDED ] || die "구간 $((idx - 1))이 $st"
  [ "$watch" = ok ] || die "구간 $((idx - 1))에서 고른 controller와 계산 기록이 맞지 않는다($watch)"
}

# ---- 다시 보내도 되는지: 로봇 action 상태의 goal이 모두 이번 판에서 받아들여진 것(known_ids)이고
#      실행 중(ACCEPTED · EXECUTING · CANCELING)이 없으면 0. 모르는 goal이 있거나 읽지 못하면 1 ----
known_ids=
safe_to_resend() {
  local s g id st
  s=$(timeout 15 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
    "/$NS/navigate_to_pose/_action/status" action_msgs/msg/GoalStatusArray 2> /dev/null) || return 1
  g=$(python3 -c 'import sys, yaml
d = next(yaml.safe_load_all(sys.stdin.read()))
for x in d["status_list"] or []:
    print(bytes(x["goal_info"]["goal_id"]["uuid"]).hex(), x["status"])' <<<"$s") || return 1
  while read -r id st; do
    [ -n "$id" ] || continue
    [[ $st == [123] ]] && return 1
    [[ " $known_ids " == *" $id "* ]] || return 1
  done <<<"$g"
  return 0
}
# ---- 칸 사이(로봇 멈춤): 온도 · throttle을 적고, 70 °C 넘으면 식을 때까지 기다린다(시간 제한 없음) ----
cool_down() {
  local raw t thr
  while :; do
    if dry || sim; then
      echo "[robot] vcgencmd measure_temp; vcgencmd get_throttled"; raw="temp=$DRY_TEMP'C"
    else
      raw=$(rs 'vcgencmd measure_temp; vcgencmd get_throttled') || die "로봇 온도를 읽지 못했다(ssh?)"
    fi
    t=$(sed -n "s/.*temp=\([0-9.]*\).*/\1/p" <<<"$raw" | head -1)
    thr=$(sed -n 's/.*throttled=\(0x[0-9a-fA-F]*\).*/\1/p' <<<"$raw" | head -1)
    [ -n "$t" ] || die "로봇 온도를 읽지 못했다: $raw"
    say "$1 앞 온도 $t °C, throttle ${thr:-?}"
    awk -v t="$t" -v m="$TEMP_MAX" 'BEGIN { exit !(t <= m) }' && return 0
    say "온도 $t °C가 $TEMP_MAX °C를 넘는다. ${TEMP_POLL_S} s 뒤 다시 본다(Ctrl+C면 정리)"
    sleep "$TEMP_POLL_S"
  done
}

# ---- 칸 시작(로봇 멈춤): 변수를 PC에서 읽어 params CSV에 적고, 다르거나 못 읽으면 멈춤 ----
pv=
csvq() { local s=${1//\"/\"\"}; echo "\"$s\""; }
prow() { echo "$RUN_ID,$1,$2,$3,$(csvq "$4"),$5" >> "$params"; }
num_eq() {
  [[ $1 =~ ^-?[0-9]*\.?[0-9]+([eE][-+]?[0-9]+)?$ ]] \
    && awk -v a="$1" -v b="$2" 'BEGIN { d = a - b; exit !(d < 1e-9 && d > -1e-9) }'
}
pcheck() {  # 칸 노드 변수 방식 기대. 방식: num(수로 같음) str(같음) in(목록에 모두) base(파일 이름 앞) end(끝) same(빈칸 빼고 같음) rec(적기만)
  local cell=$1 node=$2 name=$3 how=$4 want=$5 raw ok=1 w
  if dry; then echo "[pc] ros2 param get $node $name ($how $want)"; pv="$node $name"; return 0; fi
  raw=$(timeout 15 ros2 param get "$node" "$name" 2>&1) \
    && pv=$(sed -n 's/^.*[Vv]alues\{0,1\} \(is\|are\): //p' <<<"$raw" | head -1) && [ -n "$pv" ] \
    || { prow "$cell" "$node" "$name" "$(head -1 <<<"$raw")" 0; die "$node $name를 읽지 못했다: $raw"; }
  case $how in
    num) num_eq "$pv" "$want" || ok=0 ;;
    str) [ "$pv" = "$want" ] || ok=0 ;;
    in) for w in $want; do grep -q "'$w'" <<<"$pv" || ok=0; done ;;
    base) [[ $(basename "$pv") == "$want"* ]] || ok=0 ;;
    end) [[ $pv == *"$want" ]] || ok=0 ;;
    same) [ "${pv//[[:space:]]/}" = "${want//[[:space:]]/}" ] || ok=0 ;;
    rec) ok=rec ;;
  esac
  prow "$cell" "$node" "$name" "$pv" "$ok"
  say "변수 $node $name = $pv ($how: $ok)"
  [ "$ok" != 0 ] || die "$node $name 값 $pv가 기대($how $want)와 다르다"
}
check_cell() {  # 칸 계획기
  local cell=$1 L=$2 cs=/$NS/controller_server ps=/$NS/planner_server
  local gc=/$NS/global_costmap/global_costmap lc=/$NS/local_costmap/local_costmap
  say "== $cell 변수 확인"
  pcheck "$cell" "$cs" controller_plugins in "$BLK $RPP"
  pcheck "$cell" "$cs" "$BLK.angular_disengage_threshold" num 0.2
  pcheck "$cell" "$cs" "$BLK.max_angular_accel" num "$MAX_ACC"
  pcheck "$cell" "/$NS/bt_navigator" default_nav_to_pose_bt_xml base "nav2_tree_mppi_a3${V}_"
  pcheck "$cell" "$ps" GridBased.plugin str "${PLANNER[$L]}"
  if [ "$L" = lattice ]; then
    pcheck "$cell" "$ps" GridBased.lattice_filepath end "$LATTICE_FILE"
    pcheck "$cell" "$ps" GridBased.analytic_expansion_max_length num 0.0
    pcheck "$cell" "$gc" footprint_padding num 0.01
    pcheck "$cell" "$lc" footprint rec -
    pcheck "$cell" "$gc" footprint same "$pv"
  else
    # NavFn은 파일 값(0.01)이어야 한다
    pcheck "$cell" "$gc" footprint_padding num 0.01
    pcheck "$cell" "$gc" footprint rec -
  fi
}

# ---- 띄우기(계획기 L): 지난 launch 로그 이름 → start.sh → IDLE까지 ----
launch() {
  local L=$1 ok=0 st end
  newest_launch "logs/launch_before_$L.log" || die "로봇의 지난 launch 로그를 읽지 못했다(ssh?)"
  launch_before[$L]=$newest
  cur_L=$L; launched_L+=("$L")
  local sx=${PX[P-1]} sy=${PY[P-1]} syaw=1.5708
  if [ "$START" = O_OUT ] && [ -z "$prev" ]; then
    sx=${PX[O_OUT]}; sy=${PY[O_OUT]}
    syaw=$(awk -v a="${PY[O_OUT]}" -v b="${PY[E-3]}" -v c="${PX[O_OUT]}" -v d="${PX[E-3]}" 'BEGIN { printf "%.4f", atan2(a - b, c - d) }')
  fi
  rs "${LAUNCH_ENV[$L]} ./start.sh $NS $sx $sy $syaw $SPEED" || die "start.sh 실패($L)"
  if [ "$RVIZ" = 1 ] && [ "${#launched_L[@]}" = 1 ]; then
    if dry; then echo "[pc] RVIZ_MPPI=1 $REPO/tools/real_pode/rviz_pc.sh $NS &"
    else RVIZ_MPPI=1 setsid "$REPO/tools/real_pode/rviz_pc.sh" "$NS" > "$runs/rviz_$TAG.log" 2>&1 < /dev/null &
      say "RViz: $runs/rviz_$TAG.log (판이 끝나도 남는다. 창을 닫아 끈다)"
    fi
  fi
  say "Nav2가 뜨기를 기다린다(최대 180 s, $L)"
  if sim; then return 0; fi
  if dry; then echo "[pc] ros2 topic echo /$NS/state --once (IDLE까지)"; return 0; fi
  end=$((SECONDS + 180))
  while [ $SECONDS -lt $end ]; do
    st=$(timeout 8 ros2 topic echo "/$NS/state" --once --qos-reliability best_effort --field state 2> /dev/null | head -1)
    [ "$st" = IDLE ] && echo "$RUN_ID $(date +%T)" > "$(mark idle "$L")"
    rs 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && die "launch 로그에 실패 줄이 있다"
    [ "$st" = IDLE ] && { ok=1; break; }
    sleep 5
  done
  [ $ok = 1 ] || die "180 s 안에 IDLE이 되지 않았다($L). 마지막 상태: ${st:-없음}"
  say "배터리: $(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2>&1 | head -1)"
}
# ---- 계획기 바꾸기 전: RPP로 P-1에 돌아가(세지 않음) PAUSE → stop.sh → 새 launch 로그 이름 ----
end_launch() {
  local L=$1
  select_ctl "$RPP"
  leg - "$L" "$RPP" park O_OUT P-1
  pause 12  # TimingShim 요약 창 하나가 더 지나게
  say "== $L 내림: Nav2 PAUSE(요약 줄), stop.sh"
  pause_nav2
  pause 3
  rs './stop.sh' 2>&1 | { dry && cat || tee -a "$log"; }
  [ "${PIPESTATUS[0]}" = 0 ] || die "stop.sh 실패($L)"
  newest_launch "logs/launch_$L.log" || die "$L launch 로그 이름을 읽지 못했다(ssh?)"
  launch_after[$L]=$newest
  cur_L=
}
# ---- 카트 신호: 신호 파일이 생길 때까지 goal을 보내지 않는다(Ctrl+C면 정리) ----
wait_go() {
  [ "$WAIT_GO" = 1 ] || return 0
  # PC_SIM도 PC 명령을 실제로 보내므로 기다린다
  if dry; then echo "[pc] 기다림: 카트 신호 $go"; return 0; fi
  say "== 카트 신호를 기다린다: 카트를 놓은 뒤 touch $go (goal은 그 뒤에 보낸다)"
  while [ ! -e "$go" ]; do sleep 1; done
  say "카트 신호 받음: $(head -c 200 "$go" 2> /dev/null | tr '\n' ' ')"
}
# ---- 한 칸 주행: 이 안에서는 로봇 ssh 없음 ----
drive_cell() {  # 칸 계획기 controller [묶음 수]
  local cell=$1 L=$2 c=$3 n=${4:-$BLOCKS} b
  for ((b = 1; b <= n; b++)); do
    select_ctl "$c"
    leg "$cell" "$L" "$c" trip O_OUT E-3
    pause 2
    leg "$cell" "$L" "$c" cart E-3 Q2
    pause 2
    select_ctl "$RPP"
    leg "$cell" "$L" "$RPP" return Q2 E-3
    pause 2
    select_ctl "$c"
    leg "$cell" "$L" "$c" trip E-3 O_OUT
    pause 2
  done
}

# ---- 기록 켜기: bag이 켜진 뒤에야 정리 대상(started=1) ----
rs "rm -f logs/cpu_$TAG.pid" || die "로봇의 옛 pid 파일을 지우지 못했다"
cm=; [ "$BAG_COSTMAP" = 1 ] && cm="BAG_COSTMAP=1 "
rs "${cm}BAG_MPPI_A3=$V BAG_IMU=1 ./bag_record.sh start $NS $TAG" || die "판 bag을 켜지 못했다"
started=1
rs "setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_$TAG.csv --interval 1 \
    --match component_container --match pode_fsm > logs/cpu_$TAG.log 2>&1 < /dev/null &
    echo \$! > logs/cpu_$TAG.pid" || die "CPU 기록을 켜지 못했다"

# ---- 주행: 계획기마다 띄우고, 칸마다 온도 · 변수 확인 뒤 묶음. 첫 칸 앞에 자리 잡기(RPP, 세지 않음) ----
prev=
for L in "${LAUNCHES[@]}"; do
  [ -z "$prev" ] || end_launch "$prev"
  launch "$L"
  [ -n "$prev" ] || wait_go
  first=1
  [ "$START" = O_OUT ] && [ -z "$prev" ] && first=0
  here=()
  for ctl in "$RPP" "$BLK"; do
    if [ "$ctl" = "$RPP" ]; then cell=rpp_$L; else cell=mppi_$L; fi
    [[ " $WANT " == *" $cell "* ]] || continue
    here+=("$cell:$ctl")
  done
  # 걸음 = 칸:controller:묶음 수
  steps=()
  if [ "$ORDER" = abba ] && [ ${#here[@]} = 2 ]; then
    for ((b = 1; b <= BLOCKS; b++)); do
      if ((b % 2)); then steps+=("${here[1]}:1" "${here[0]}:1"); else steps+=("${here[0]}:1" "${here[1]}:1"); fi
    done
  else
    for x in "${here[@]}"; do steps+=("$x:$BLOCKS"); done
  fi
  checked=" "
  for x in "${steps[@]}"; do
    IFS=: read -r cell ctl n <<<"$x"
    cool_down "$cell"
    [[ $checked == *" $cell "* ]] || { check_cell "$cell" "$L"; checked+="$cell "; }
    if [ $first = 1 ]; then
      select_ctl "$RPP"
      leg - "$L" "$RPP" start P-1 O_OUT
      pause 2
      first=0
    fi
    drive_cell "$cell" "$L" "$ctl" "$n"
  done
  prev=$L
done
say "$TAG 끝: 칸 $WANT, 칸마다 묶음 $BLOCKS개 모두 SUCCEEDED"
pause 12  # TimingShim 요약 창 하나가 더 지나게
exit 0
