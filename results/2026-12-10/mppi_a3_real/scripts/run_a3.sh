#!/usr/bin/env bash
# MPPI 후보 A3 · RPP 번갈아 실물 판(pode2). 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓은 뒤 PC에서:  run_a3.sh
# 바탕: 12-03 run_g.sh(c2ee1dc3). 디스커버리 서버가 PC에서 먼저 돌아야 한다.
# 온도 확인(70 °C 넘으면 끝 코드 2) → 판 bag · CPU 기록 → MPPI_A3=1로 띄움 → 자리 잡기(RPP, P-1 → O_OUT)
# → 묶음 6개(ABBA: A3 RPP RPP A3 A3 RPP). 한 묶음(controller C) =
#   C: O_OUT → E-3 (trip), E-3 → Q2 (cart) | RPP: Q2 → E-3 (return, 판정 밖) | C: E-3 → O_OUT (trip)
# controller는 로봇이 멈춘 동안 /<ns>/controller_selector로 고른다. 스택은 다시 띄우지 않는다.
# 다리 중간에는 로봇 ssh를 하지 않는다(시작 · 정리 때만, ControlMaster 연결 하나를 다시 쓴다).
# 끝나면(실패 · Ctrl+C 포함) RPP로 되돌리고 Nav2 PAUSE → stop.sh → CPU 기록 · bag 끔 → 가져오기.
# 다르게: TAG=.. RVIZ=0 BLOCKS=n(앞 n묶음만) DRY=1(명령만 출력) DRY_TEMP=72.5(DRY · PC_SIM의 가짜 온도)
# PC_SIM=1: 로봇 명령은 출력만, PC 명령은 실제로 보낸다(PC Gazebo 스택용). OUT_DIR=<기록 폴더> 필요
set -uo pipefail
R=${ROBOT_HOST:-pinky@192.168.0.201}
NS=${NS:-pode2}
TAG=${TAG:-1210_a3}
# 실행 번호: 표식에 적어 실행서 7.5.4가 이번 실행의 표식인지 가린다(비면 지금 시각)
RUN_ID=${RUN_ID-$(date +%s%N)}
DRY=${DRY:-0}
PC_SIM=${PC_SIM:-0}
RVIZ=${RVIZ:-1}
BLOCKS=${BLOCKS:-6}
DRY_TEMP=${DRY_TEMP:-50.0}
SPEED=${SPEED:-0.12}
TEMP_MAX=70.0
LEG_TIMEOUT_S=120
here=$(dirname "$(readlink -f "$0")")
plan=$(dirname "$here")
REPO=$(cd "$here/../../../.." && pwd)
out="$plan/robot"
runs=${OUT_DIR:-$plan/runs}
[ "$PC_SIM" = 1 ] && { runs=${OUT_DIR:?PC_SIM=1 needs OUT_DIR}; RVIZ=0; }
log="$runs/run_$TAG.log"
legs="$runs/legs_$TAG.csv"
# 시작 판정 표식(실행서 7.5.4): IDLE을 본 시각, 이 판에서 가져온 새 launch 로그 경로
idle_mark="$runs/idle_$TAG.txt"
launch_mark="$runs/launch_$TAG.txt"

A3=FollowPathMPPI_G_settle_A3
RPP=FollowPathGoal
MPPI_CTLS=("$A3")
ORDER=("$A3" "$RPP" "$RPP" "$A3" "$A3" "$RPP")
# 자리(map, m). yaw: 도 또는 dir(지난 자리 → 이 자리 방향, run_g.sh와 같다)
declare -A PX=([P-1]=0.12 [O_OUT]=0.18 [E-3]=0.64 [Q2]=1.66)
declare -A PY=([P-1]=0.10 [O_OUT]=0.62 [E-3]=0.24 [Q2]=0.15)
declare -A PYAW=([P-1]=90 [O_OUT]=dir [E-3]=90 [Q2]=0)

[[ $DRY == 0 || $DRY == 1 ]] || { echo "bad DRY: $DRY"; exit 2; }
[[ $PC_SIM == 0 || $PC_SIM == 1 ]] || { echo "bad PC_SIM: $PC_SIM"; exit 2; }
[[ $DRY == 1 && $PC_SIM == 1 ]] && { echo "DRY=1 and PC_SIM=1 do not go together"; exit 2; }
[[ $BLOCKS =~ ^[0-9]+$ ]] && (( BLOCKS >= 1 && BLOCKS <= ${#ORDER[@]} )) || { echo "bad BLOCKS: $BLOCKS"; exit 2; }
[[ $NS =~ ^[a-z_][a-z0-9_]*$ ]] || { echo "bad NS: $NS"; exit 2; }
ORDER=("${ORDER[@]:0:$BLOCKS}")
[[ $RVIZ == 0 || $RVIZ == 1 ]] || { echo "bad RVIZ: $RVIZ"; exit 2; }
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
[[ $RUN_ID =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad RUN_ID: $RUN_ID"; exit 2; }
[[ $DRY_TEMP =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "bad DRY_TEMP: $DRY_TEMP"; exit 2; }
[[ $SPEED =~ ^[0-9]*\.?[0-9]+$ ]] || { echo "bad SPEED: $SPEED"; exit 2; }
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

# ---- 끝낼 때 (Ctrl+C, 실패 포함) ----
started=0
launched=0
launch_before=
cleanup() {
  trap - EXIT
  trap '' INT TERM
  if [ $started != 1 ]; then close_master; return; fi
  dry || echo "정리 중에는 Ctrl+C가 듣지 않는다"
  say "== 내리는 중: RPP로 되돌리고 Nav2 PAUSE(요약 줄), 스택 정지"
  quiet timeout 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local \
    --qos-reliability reliable "/$NS/controller_selector" std_msgs/msg/String "{data: $RPP}"
  quiet timeout 30 ros2 service call "/$NS/lifecycle_manager_navigation/manage_nodes" \
    nav2_msgs/srv/ManageLifecycleNodes "{command: 1}" || say "PAUSE 실패: 요약 줄이 없을 수 있다"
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
  local launch=logs/launch_LATEST.log
  dry || launch=$(rs 'ls -t logs/launch_*.log | head -1')
  pc mkdir -p "$out"
  local fresh=0
  dry || [ -e "$out/$(basename "$launch")" ] || fresh=1
  pc setsid -w scp -q "${SSH_OPTS[@]}" -r "$R:nav2fleet_real/bags/$TAG" "$out/"
  local fetched=0
  pc setsid -w scp -q "${SSH_OPTS[@]}" "$R:nav2fleet_real/logs/cpu_$TAG.*" "$R:nav2fleet_real/logs/bag_$TAG*.log" "$out/"
  pc setsid -w scp -q "${SSH_OPTS[@]}" "$R:nav2fleet_real/$launch" "$out/" && fetched=1
  if ! dry; then
    if [ "$launched" = 1 ] && [ "$launch" != "$launch_before" ] && [ "$fresh" = 1 ] \
      && [ "$fetched" = 1 ] && [ -s "$out/$(basename "$launch")" ]; then
      echo "$RUN_ID $out/$(basename "$launch")" > "$launch_mark"
    else
      say "!!! 이 판의 새 launch 로그가 없다(start.sh 전에 멈췄거나 못 가져옴). 시작 판정은 손으로 한다 !!!"
    fi
  fi
  close_master
  say "가져온 곳: $out ($(basename "$launch"))"
  say "== 기록만(판정 밖, criteria.md): A3 계산 시간"
  pc python3 "$REPO/tools/mppi_timing/timing_report.py" --bag "$out/$TAG" --controller "$A3"
}
trap cleanup EXIT
trap 'say "Ctrl+C"; exit 130' INT TERM

# ---- 시작 전 확인: 맨 처음 온도. 넘으면 아무것도 띄우지 않고 2 ----
if ! dry && ! sim; then
  for f in "$out/$TAG" "$legs" "$idle_mark" "$launch_mark"; do
    [ ! -e "$f" ] || die "PC에 $f가 이미 있다. TAG를 바꾼다"
  done
  mkdir -p "$runs"
fi
sim && { [ ! -e "$legs" ] || die "$legs가 이미 있다. TAG를 바꾼다"; mkdir -p "$runs"; }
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

if sim; then
  echo "tag,idx,block,ctl,kind,from,to,cli_s,status,compute_ms" > "$legs"
elif ! dry; then
  ss -lun | grep -q ':11811 ' || die "PC 디스커버리 서버(11811)가 없다. tools/real_pode/discovery_server.sh 먼저"
  rs '[ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null' && die "로봇에서 launch가 이미 돈다(stop.sh 먼저)"
  rs "[ ! -e bags/$TAG ]" || die "로봇에 bags/$TAG가 이미 있다. TAG를 바꾼다"
  SUPER=1 source "$REPO/tools/real_pode/pc_env.sh" || die "pc_env.sh"
  [ "${ROS_DOMAIN_ID:-}" = 6 ] || die "ROS_DOMAIN_ID가 6이 아니다(${ROS_DOMAIN_ID:-없음})"
  echo "tag,idx,block,ctl,kind,from,to,cli_s,status,compute_ms" > "$legs"
fi
say "== $TAG 시작: $NS 속도 $SPEED, 묶음 ${#ORDER[@]}개 (DRY=$DRY), 실행 번호 $RUN_ID"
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

# ---- 한 다리: goal을 보내고, 그동안 A3 compute_ms를 지켜 고른 controller가 돌았는지 본다 ----
idx=0
quat() {  # yaw(도 또는 dir) 시작x 시작y 끝x 끝y
  python3 -c "import math,sys
y=sys.argv[1]
a=math.atan2(float(sys.argv[5])-float(sys.argv[3]),float(sys.argv[4])-float(sys.argv[2])) if y=='dir' else math.radians(float(y))
print(round(math.sin(a/2),6), round(math.cos(a/2),6))" "$@"
}
leg() {  # 묶음 controller kind 출발 도착
  local block=$1 ctl=$2 kind=$3 from=$4 to=$5 qz qw t0 t1 res st secs watch=ok c
  local fx=${PX[$from]} fy=${PY[$from]} tx=${PX[$to]} ty=${PY[$to]}
  read -r qz qw < <(quat "${PYAW[$to]}" "$fx" "$fy" "$tx" "$ty")
  [ -n "${qw:-}" ] || die "quaternion failed"
  local goal="{pose: {header: {frame_id: map}, pose: {position: {x: $tx, y: $ty}, orientation: {z: $qz, w: $qw}}}}"
  say "구간 $idx 묶음 $block $ctl $kind $from -> $to ($tx, $ty)"
  if dry; then
    for c in "${MPPI_CTLS[@]}"; do echo "[pc] 지켜봄: ros2 topic echo --once /$NS/$c/compute_ms std_msgs/msg/Float32"; done
    echo "[pc] timeout --foreground -s INT -k 10 $LEG_TIMEOUT_S ros2 action send_goal /$NS/navigate_to_pose nav2_msgs/action/NavigateToPose \"$goal\""
    idx=$((idx + 1)); return 0
  fi
  local tmp; tmp=$(mktemp -d)
  local pids=()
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
  # A3 다리는 A3 compute_ms가 와야 하고, RPP 다리는 오지 않아야 한다
  for c in "${MPPI_CTLS[@]}"; do
    if grep -q "data:" "$tmp/$c"; then [ "$c" = "$ctl" ] || watch="extra:$c"
    elif [ "$c" = "$ctl" ]; then watch="missing:$c"; fi
  done
  rm -rf -- "$tmp"
  echo "$TAG,$idx,$block,$ctl,$kind,$from,$to,$secs,$st,$watch" >> "$legs"
  say "구간 $idx 끝: $secs s $st (compute_ms 확인 $watch)"
  idx=$((idx + 1))
  [ "$st" = SUCCEEDED ] || die "구간 $((idx - 1))이 $st"
  [ "$watch" = ok ] || die "구간 $((idx - 1))에서 고른 controller와 계산 기록이 맞지 않는다($watch)"
}

# ---- 기록 켜기: bag이 켜진 뒤에야 정리 대상(started=1) ----
rs "rm -f logs/cpu_$TAG.pid" || die "로봇의 옛 pid 파일을 지우지 못했다"
rs "BAG_MPPI_A3=1 BAG_IMU=1 ./bag_record.sh start $NS $TAG" || die "판 bag을 켜지 못했다"
started=1
rs "setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_$TAG.csv --interval 1 \
    --match component_container --match pode_fsm > logs/cpu_$TAG.log 2>&1 < /dev/null &
    echo \$! > logs/cpu_$TAG.pid" || die "CPU 기록을 켜지 못했다"

# ---- 띄우기 ----
dry || launch_before=$(rs 'ls -t logs/launch_*.log 2> /dev/null | head -1') \
  || die "로봇의 지난 launch 로그를 읽지 못했다(ssh?)"
launched=1
rs "MPPI_A3=1 ./start.sh $NS ${PX[P-1]} ${PY[P-1]} 1.5708 $SPEED" || die "start.sh 실패"
if [ "$RVIZ" = 1 ]; then
  if dry; then echo "[pc] RVIZ_MPPI=1 $REPO/tools/real_pode/rviz_pc.sh $NS &"
  else RVIZ_MPPI=1 setsid "$REPO/tools/real_pode/rviz_pc.sh" "$NS" > "$runs/rviz_$TAG.log" 2>&1 < /dev/null &
    say "RViz: $runs/rviz_$TAG.log (판이 끝나도 남는다. 창을 닫아 끈다)"
  fi
fi

# ---- 준비될 때까지: IDLE, controller 목록, 트리는 A3 사본(확인 실패면 멈춤) ----
say "Nav2가 뜨기를 기다린다(최대 180 s)"
check_stack() {
  local plugins tree
  plugins=$(timeout 15 ros2 param get "/$NS/controller_server" controller_plugins 2>&1) \
    || die "controller 목록을 읽지 못했다: $plugins"
  say "controller: $plugins"
  grep -q "'$A3'" <<<"$plugins" && grep -q "'$RPP'" <<<"$plugins" || die "controller 목록에 $A3 · $RPP가 없다"
  tree=$(timeout 15 ros2 param get "/$NS/bt_navigator" default_nav_to_pose_bt_xml 2>&1) \
    || die "행동 트리를 읽지 못했다: $tree"
  say "트리: $tree"
  grep -q nav2_tree_mppi_a3_ <<<"$tree" || die "트리가 A3 사본(nav2_tree_mppi_a3_)이 아니다"
}
if sim; then
  check_stack
elif dry; then
  echo "[pc] ros2 topic echo /$NS/state --once (IDLE까지)"
  echo "[pc] ros2 param get /$NS/controller_server controller_plugins ($A3, $RPP 포함)"
  echo "[pc] ros2 param get /$NS/bt_navigator default_nav_to_pose_bt_xml (nav2_tree_mppi_a3_ 포함, 실패면 멈춤)"
else
  ok=0
  end=$((SECONDS + 180))
  while [ $SECONDS -lt $end ]; do
    st=$(timeout 8 ros2 topic echo "/$NS/state" --once --qos-reliability best_effort --field state 2> /dev/null | head -1)
    [ "$st" = IDLE ] && echo "$RUN_ID $(date +%T)" > "$idle_mark"
    rs 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && die "launch 로그에 실패 줄이 있다"
    [ "$st" = IDLE ] && { ok=1; break; }
    sleep 5
  done
  [ $ok = 1 ] || die "180 s 안에 IDLE이 되지 않았다. 마지막 상태: ${st:-없음}"
  check_stack
  say "배터리: $(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2>&1 | head -1)"
fi

# ---- 주행: 자리 잡기(RPP, 세지 않음) 뒤 묶음. 이 아래로는 로봇 ssh 없음 ----
select_ctl "$RPP"
leg 0 "$RPP" start P-1 O_OUT
pause 2
for b in "${!ORDER[@]}"; do
  ctl=${ORDER[$b]}
  select_ctl "$ctl"
  leg $((b + 1)) "$ctl" trip O_OUT E-3
  pause 2
  leg $((b + 1)) "$ctl" cart E-3 Q2
  pause 2
  select_ctl "$RPP"
  leg $((b + 1)) "$RPP" return Q2 E-3
  pause 2
  select_ctl "$ctl"
  leg $((b + 1)) "$ctl" trip E-3 O_OUT
  pause 2
done
say "$TAG 끝: 묶음 ${#ORDER[@]}개 모두 SUCCEEDED"
pause 12  # TimingShim 요약 창 하나가 더 지나게
exit 0
