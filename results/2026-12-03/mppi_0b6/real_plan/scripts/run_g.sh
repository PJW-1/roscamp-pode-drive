#!/usr/bin/env bash
# MPPI 지연 보상 G 실물 판(pode2). 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓은 뒤 PC에서:  run_g.sh
# 계획: docs/mppi_delay_comp_real_plan_2026-12-03.md. 디스커버리 서버가 PC에서 먼저 돌아야 한다.
# 기록(판 bag, CPU)을 켜고 MPPI_G=1로 띄운 뒤 O_OUT (0.18, 0.62) ↔ E-3 (0.64, 0.24)를
# L1 · G · RPP 번갈아 각 10구간 돈다. 한 묶음 = 한 controller로 E-3에 갔다가 O_OUT으로 돌아오는 2구간.
# controller는 묶음 사이(로봇이 멈춘 동안) /<ns>/controller_selector로 고른다. 스택은 다시 띄우지 않는다.
# 끝나면(실패 · Ctrl+C 포함) RPP로 되돌리고 Nav2를 PAUSE해 요약 줄을 남긴 뒤 내리고 기록을 가져온다.
# 다르게: TAG=.. RVIZ=0(RViz 안 띄움) DRY=1(명령만 출력. 로봇 · ROS 없이 순서 확인) run_g.sh
# PC_SIM=1: 로봇 명령(ssh · scp)은 출력만 하고 PC 명령(고르기 · 지켜보기 · goal · PAUSE)은 실제로 보낸다.
#   PC의 Gazebo 스택(pc_sim_dry.sh)에 쓴다. NS=pode1 BLOCKS=3 OUT_DIR=<기록 폴더>로 줄인다. RViz는 띄우지 않는다
set -uo pipefail
R=${ROBOT_HOST:-pinky@192.168.0.201}
NS=${NS:-pode2}
TAG=${TAG:-1203_g}
DRY=${DRY:-0}
PC_SIM=${PC_SIM:-0}
RVIZ=${RVIZ:-1}
BLOCKS=${BLOCKS:-15}
SPEED=0.12
LEG_TIMEOUT_S=120  # 12-02 laps.sh와 같다
here=$(dirname "$(readlink -f "$0")")
plan=$(dirname "$here")
REPO=$(cd "$here/../../../../.." && pwd)
out="$plan/robot"
runs="$plan/runs"
[ "$PC_SIM" = 1 ] && { runs=${OUT_DIR:?PC_SIM=1 needs OUT_DIR}; RVIZ=0; }
log="$runs/run_$TAG.log"
legs="$runs/legs_$TAG.csv"

L1=FollowPathMPPI
G=FollowPathMPPI_G
RPP=FollowPathGoal
MPPI_CTLS=("$L1" "$G")
# 묶음 순서: tools/nav_bench/metrics.py run_order(r, [L1, G, RPP])를 r = 0..4로 이은 것(시험이 견준다)
ORDER=("$L1" "$G" "$RPP"  "$G" "$RPP" "$L1"  "$RPP" "$L1" "$G"  "$RPP" "$G" "$L1"  "$L1" "$RPP" "$G")
SX=0.12; SY=0.10      # 출발 P-1
AX=0.18; AY=0.62      # O_OUT
BX=0.64; BY=0.24      # E-3

[[ $DRY == 0 || $DRY == 1 ]] || { echo "bad DRY: $DRY"; exit 2; }
[[ $PC_SIM == 0 || $PC_SIM == 1 ]] || { echo "bad PC_SIM: $PC_SIM"; exit 2; }
[[ $DRY == 1 && $PC_SIM == 1 ]] && { echo "DRY=1 and PC_SIM=1 do not go together"; exit 2; }
[[ $BLOCKS =~ ^[0-9]+$ ]] && (( BLOCKS >= 1 && BLOCKS <= ${#ORDER[@]} )) || { echo "bad BLOCKS: $BLOCKS"; exit 2; }
[[ $NS =~ ^[a-z_][a-z0-9_]*$ ]] || { echo "bad NS: $NS"; exit 2; }
ORDER=("${ORDER[@]:0:$BLOCKS}")
[[ $RVIZ == 0 || $RVIZ == 1 ]] || { echo "bad RVIZ: $RVIZ"; exit 2; }
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
dry() { [ "$DRY" = 1 ]; }
sim() { [ "$PC_SIM" = 1 ]; }

# 미리 돌리기는 파일을 쓰지 않고 화면에만 낸다
say() { if dry; then echo "$*"; else echo "$(date +%T) $*" | tee -a "$log"; fi; }
die() { say "멈춤: $*"; exit 1; }
# 원격 명령. 미리 돌리기 · PC_SIM은 출력만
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
rs() {
  if dry || sim; then echo "[robot] $1"; return 0; fi
  ssh -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 "$R" "cd ~/nav2fleet_real || exit 1; $1"
}
# PC 명령. 미리 돌리기는 출력만
pc() {
  if dry; then echo "[pc] $*"; return 0; fi
  "$@"
}
# 출력을 버리는 PC 명령(미리 돌리기는 명령 줄을 낸다)
quiet() {
  if dry; then echo "[pc] $*"; return 0; fi
  "$@" > /dev/null
}
pause() { dry || sleep "$1"; }

# ---- 시작 전 확인 ----
if sim; then
  [ ! -e "$legs" ] || die "$legs가 이미 있다. TAG를 바꾼다"
  mkdir -p "$runs"
  echo "pc_time,tag,idx,block,controller,leg,goal_x,goal_y,cli_s,status,counted,watch" > "$legs"
elif ! dry; then
  rs true || die "로봇 $R에 ssh가 안 된다"
  ss -lun | grep -q ':11811 ' || die "PC 디스커버리 서버(11811)가 없다. tools/real_pode/discovery_server.sh 먼저"
  rs '[ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null' && die "로봇에서 launch가 이미 돈다(stop.sh 먼저)"
  rs "[ ! -e bags/$TAG ]" || die "로봇에 bags/$TAG가 이미 있다. TAG를 바꾼다"
  [ ! -e "$out/$TAG" ] && [ ! -e "$legs" ] || die "PC에 $out/$TAG 또는 $legs가 이미 있다. TAG를 바꾼다"
  mkdir -p "$out" "$runs"
  SUPER=1 source "$REPO/tools/real_pode/pc_env.sh" || die "pc_env.sh"
  echo "pc_time,tag,idx,block,controller,leg,goal_x,goal_y,cli_s,status,counted,watch" > "$legs"
fi
say "== $TAG 시작: $NS 속도 $SPEED, 묶음 ${#ORDER[@]}개 x 2구간 (DRY=$DRY)"
dry || sim || say "로봇 코드: $(rs 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')"
say "throttle 시작: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"

# ---- controller 고르기: 구간 사이에만. 남는 메시지(transient_local)를 BT가 다음 goal에서 읽는다 ----
select_ctl() {
  say "고름: $1"
  quiet timeout 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local \
    --qos-reliability reliable "/$NS/controller_selector" std_msgs/msg/String "{data: $1}" \
    || die "controller_selector에 $1을 보내지 못했다"
  pause 2
}

# ---- 한 구간: goal을 보내고, 그동안 두 MPPI의 compute_ms를 지켜 고른 controller가 돌았는지 본다 ----
idx=0
quat() { python3 -c "import math; a=math.atan2($4-$2,$3-$1)/2; print(round(math.sin(a),6), round(math.cos(a),6))"; }
leg() {  # 묶음 controller 이름 시작x 시작y 끝x 끝y 셈(1/0)
  local block=$1 ctl=$2 name=$3 counted=$8 qz qw t0 t1 res st secs watch=ok c
  read -r qz qw < <(quat "$4" "$5" "$6" "$7")
  [ -n "${qw:-}" ] || die "quaternion failed"
  local goal="{pose: {header: {frame_id: map}, pose: {position: {x: $6, y: $7}, orientation: {z: $qz, w: $qw}}}}"
  say "구간 $idx 묶음 $block $ctl $name -> ($6, $7)"
  if dry; then
    for c in "${MPPI_CTLS[@]}"; do echo "[pc] 지켜봄: ros2 topic echo --once /$NS/$c/compute_ms std_msgs/msg/Float32"; done
    echo "[pc] timeout --foreground -s INT -k 10 $LEG_TIMEOUT_S ros2 action send_goal /$NS/navigate_to_pose nav2_msgs/action/NavigateToPose \"$goal\""
    idx=$((idx + 1)); return 0
  fi
  local tmp; tmp=$(mktemp -d)
  local pids=()
  for c in "${MPPI_CTLS[@]}"; do
    # --foreground: run_g.sh 그룹에 남아 바깥 신호가 닿게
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
  # 고른 MPPI만 compute_ms를 내야 한다(RPP면 둘 다 없어야)
  for c in "${MPPI_CTLS[@]}"; do
    if grep -q "data:" "$tmp/$c"; then [ "$c" = "$ctl" ] || watch="extra:$c"
    elif [ "$c" = "$ctl" ]; then watch="missing:$c"; fi
  done
  rm -rf -- "$tmp"
  echo "$(date +%T),$TAG,$idx,$block,$ctl,$name,$6,$7,$secs,$st,$counted,$watch" >> "$legs"
  say "구간 $idx 끝: $secs s $st (compute_ms 확인 $watch)"
  idx=$((idx + 1))
  [ "$st" = SUCCEEDED ] || die "구간 $((idx - 1))이 $st"
  [ "$watch" = ok ] || die "구간 $((idx - 1))에서 고른 controller와 계산 기록이 맞지 않는다($watch)"
}

# ---- 묶음 사이 확인: 지금 쓰로틀 · 50 ms 넘는 MPPI 호출 ----
health() {
  local th over
  sim && return 0
  th=$(rs 'vcgencmd get_throttled' | sed -n 's/.*throttled=\(0x[0-9a-fA-F]*\).*/\1/p')
  over=$(rs 'grep -cE "timing FollowPathMPPI(_G)?: .*over_slow=[1-9]" "$(ls -t logs/launch_*.log | head -1)"')
  dry && return 0
  say "확인: throttled=$th, 50 ms 넘은 창 ${over:-?}개, 온도 $(rs 'vcgencmd measure_temp')"
  [ -n "$th" ] && (( (th & 0xF) == 0 )) || die "지금 쓰로틀 비트가 켜졌다($th)"
  [ "${over:-1}" = 0 ] || die "MPPI 호출이 50 ms를 넘었다(launch 로그 timing 줄 over_slow)"
}

# ---- 끝낼 때 (Ctrl+C, 실패 포함) ----
started=0
cleanup() {
  trap - EXIT
  trap '' INT TERM
  [ $started = 1 ] || return
  dry || echo "정리 중에는 Ctrl+C가 듣지 않는다"
  say "== 내리는 중: RPP로 되돌리고 Nav2 PAUSE(요약 줄), 스택 정지"
  quiet timeout 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local \
    --qos-reliability reliable "/$NS/controller_selector" std_msgs/msg/String "{data: $RPP}"
  quiet timeout 30 ros2 service call "/$NS/lifecycle_manager_navigation/manage_nodes" \
    nav2_msgs/srv/ManageLifecycleNodes "{command: 1}" || say "PAUSE 실패: 요약 줄이 없을 수 있다"
  pause 3
  if sim; then
    rs './stop.sh'; rs './bag_record.sh stop'
    say "PC_SIM: 스택 · bag 정지와 분석은 pc_sim_dry.sh가 한다"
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
  pc setsid -w scp -q -r "$R:nav2fleet_real/bags/$TAG" "$out/"
  pc setsid -w scp -q "$R:nav2fleet_real/logs/cpu_$TAG.*" "$R:nav2fleet_real/logs/bag_$TAG*.log" \
    "$R:nav2fleet_real/$launch" "$out/"
  say "가져온 곳: $out ($(basename "$launch"))"
  say "== 판정 재료(계산 시간: p95 25 ms 이하, 50 ms 초과 0번 · 설계 9절)"
  for c in "${MPPI_CTLS[@]}"; do
    pc python3 "$REPO/tools/mppi_timing/timing_report.py" --bag "$out/$TAG" --controller "$c" \
      --max-p95 25 --max-over-slow 0
  done
  # g_valid.py는 <폴더>/launch_*.out과 <폴더>/bag을 읽는다
  pc mkdir -p "$out/${TAG}_gvalid"
  pc ln -sfn "../$TAG" "$out/${TAG}_gvalid/bag"
  pc ln -sfn "../$(basename "$launch")" "$out/${TAG}_gvalid/launch_real.out"
  pc python3 "$REPO/results/2026-12-03/mppi_0b6/sim/g_valid.py" --run "$out/${TAG}_gvalid" \
    --ns "/$NS" --name "$G" --others "$L1"
  pc python3 "$plan/real_legs.py" --bag "$out/$TAG" --legs "$legs" --ns "/$NS" \
    --log "$out/$(basename "$launch")" --out-dir "$plan/analysis/$TAG"
}
trap cleanup EXIT
trap 'say "Ctrl+C"; exit 130' INT TERM

# ---- 기록 켜기 ----
rs "rm -f logs/cpu_$TAG.pid" || die "로봇의 옛 pid 파일을 지우지 못했다"
started=1
rs "BAG_MPPI_G=1 BAG_MPPI_DIAG=1 ./bag_record.sh start $NS $TAG" || die "판 bag을 켜지 못했다"
# 로봇의 cpu_log.py가 --all을 알 때만 전체 프로세스 · 분해 열을 켠다(옛 판이면 그대로)
cpu_flags="--all --split"
if ! dry && ! sim; then
  cpu_flags=$(rs 'python3 cpu_log.py --help 2>&1 | grep -q -- --all && echo "--all --split"; true') \
    || die "로봇의 cpu_log.py를 확인하지 못했다"
  [ -n "$cpu_flags" ] || say "로봇의 cpu_log.py가 옛 판이라 --all --split 없이 켠다"
fi
rs "setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_$TAG.csv --interval 1 $cpu_flags --match component_container --match pode_fsm > logs/cpu_$TAG.log 2>&1 < /dev/null &
    echo \$! > logs/cpu_$TAG.pid" || die "CPU 기록을 켜지 못했다"

# ---- 띄우기 ----
rs "MPPI_G=1 ./start.sh $NS $SX $SY 1.5708 $SPEED" || die "start.sh 실패"
if [ "$RVIZ" = 1 ]; then
  if dry; then echo "[pc] RVIZ_MPPI=1 $REPO/tools/real_pode/rviz_pc.sh $NS &"
  else RVIZ_MPPI=1 setsid "$REPO/tools/real_pode/rviz_pc.sh" "$NS" > "$runs/rviz_$TAG.log" 2>&1 < /dev/null &
    say "RViz: $runs/rviz_$TAG.log (판이 끝나도 남는다. 창을 닫아 끈다)"
  fi
fi

# ---- 준비될 때까지: Nav2 active 뒤 IDLE, G 줄, controller 목록, 트리는 RPP 그대로 ----
say "Nav2가 뜨기를 기다린다(최대 180 s)"
if sim; then
  plugins=$(timeout 15 ros2 param get "/$NS/controller_server" controller_plugins 2>&1)
  say "controller: $plugins"
  grep -q "'$L1'" <<<"$plugins" && grep -q "'$G'" <<<"$plugins" || die "controller 목록에 $L1 · $G가 없다"
  tree=$(timeout 15 ros2 param get "/$NS/bt_navigator" default_nav_to_pose_bt_xml 2>&1)
  say "트리: $tree"
  grep -q nav2_tree_mppi <<<"$tree" && die "트리가 MPPI 기본 사본이다"
elif dry; then
  echo "[pc] ros2 topic echo /$NS/state --once (IDLE까지)"
  echo "[robot] grep 'MPPI G on' 최신 launch 로그"
  echo "[pc] ros2 param get /$NS/controller_server controller_plugins ($L1, $G 포함)"
  echo "[pc] ros2 param get /$NS/bt_navigator default_nav_to_pose_bt_xml (nav2_tree_mppi 아님)"
else
  ok=0
  end=$((SECONDS + 180))
  while [ $SECONDS -lt $end ]; do
    st=$(timeout 8 ros2 topic echo "/$NS/state" --once --qos-reliability best_effort --field state 2> /dev/null | head -1)
    rs 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && die "launch 로그에 실패 줄이 있다"
    [ "$st" = IDLE ] && { ok=1; break; }
    sleep 5
  done
  [ $ok = 1 ] || die "180 s 안에 IDLE이 되지 않았다. 마지막 상태: ${st:-없음}"
  rs 'grep -q "MPPI G on" "$(ls -t logs/launch_*.log | head -1)"' || die "launch 로그에 MPPI G on 줄이 없다"
  plugins=$(timeout 15 ros2 param get "/$NS/controller_server" controller_plugins 2>&1)
  say "controller: $plugins"
  grep -q "'$L1'" <<<"$plugins" && grep -q "'$G'" <<<"$plugins" || die "controller 목록에 $L1 · $G가 없다"
  tree=$(timeout 15 ros2 param get "/$NS/bt_navigator" default_nav_to_pose_bt_xml 2>&1)
  say "트리: $tree"
  grep -q nav2_tree_mppi <<<"$tree" && die "트리가 MPPI 기본 사본이다(MPPI=1이 섞였다)"
  say "배터리: $(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2>&1 | head -1)"
fi

# ---- 주행: 출발 구간(RPP, 세지 않음) 뒤 묶음 15개 ----
select_ctl "$RPP"
leg 0 "$RPP" start "$SX" "$SY" "$AX" "$AY" 0
pause 2
for b in "${!ORDER[@]}"; do
  ctl=${ORDER[$b]}
  health
  select_ctl "$ctl"
  leg $((b + 1)) "$ctl" to_e3 "$AX" "$AY" "$BX" "$BY" 1
  pause 2
  leg $((b + 1)) "$ctl" to_oout "$BX" "$BY" "$AX" "$AY" 1
  pause 2
done
say "$TAG 끝: 묶음 ${#ORDER[@]}개 모두 SUCCEEDED"
pause 12  # TimingShim 요약 창 하나가 더 지나게
exit 0
