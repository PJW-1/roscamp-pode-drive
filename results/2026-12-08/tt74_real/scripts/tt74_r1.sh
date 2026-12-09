#!/usr/bin/env bash
# TT-74 실물 R1 `oe3` 판, 스택 하나(pode2). 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓은 뒤 PC에서:
#   STACK=A1 TAG=1208_A1 tt74_r1.sh
# 기준: docs/tt74_real_criteria_2026-12-07.md(브랜치 docs/tt74-real-criteria-2026-12-07) 2.2 · 2.3 · 5절, 7절 P3.
# 원본: exp/mppi-0b6-2026-12-03 642a6ac2 results/2026-12-03/mppi_0b6/real_plan/scripts/run_g.sh. 바꾼 것:
#   - 스택 하나만 돈다. STACK A1 · A2 = 후보 (가)(정착 켬, regen 끔), B1 · B2 = 후보 (나)(정착 켬, regen 켬).
#     짝 순서(R = RPP 짝, C = 후보 짝): A1 · B2 = R C R C R C, B1 · A2 = C R C R C R. 짝 = O_OUT → E-3, E-3 → O_OUT.
#   - 뜬 뒤 첫 구간 전에 ros2 param get 셋(2.2절)으로 정착 · regen 값을 확인한다. 다르면 돌지 않는다.
#   - 구간마다 compute_ms 맞물림(고른 MPPI만 compute_ms를 냄)을 본다. 어긋나면(D5) 멈추지 않고 그 짝을 다시 돌기에 올린다.
#   - 짝마다 운영자 메모를 받는다(S2 접촉 · S4 개입 · D1 위치 깨짐 · D4 외부 원인). D1 · D4 · D5가 있는 짝은 스택 끝에
#     같은 controller로 다시 돈다(스택마다 2짝까지, 5절). 버릴지는 판정 스크립트가 bag과 실패 여부로 정한다.
#   - 묶음 사이 50 ms 초과 · 쓰로틀이면 멈춘다(기본, 0절 10번). 배터리 40 % 미만이면 지금 짝 뒤 멈춘다(D3).
#   - 마지막 구간 뒤 내리기 전에 줄자 확인(D2): 운영자가 O_OUT 십자 대비 로봇 중심 x y(cm)를 넣고, 같은 순간
#     amcl_pose 하나를 받아 함께 적는다. 차이가 0.05 m를 넘으면 판 기록에 D2 표시를 한다.
#   - 내리기 전 Nav2 PAUSE를 timeout -k로(멈추지 않게), SSH_MUX=1(접속 하나) 기본.
#   - goal은 로봇에서 보낸다: 로봇 쪽 timeout(구간 최대 시간 LEG_TIMEOUT_S)이 SIGINT로 ros2 action send_goal을 끝내면
#     CLI가 goal을 취소한다. 새 세션(setsid)이고 출력은 로봇 파일이라 SSH가 끊겨도 로봇에서 스스로 끝난다.
#     PC는 goal 도중 1 s마다 로봇에 ping하고, 3번 잇달아 안 되거나 ssh가 끊기면 바퀴를 손으로 멈추라고 크게 찍고
#     스택을 멈춘다(무엇이 보장되고 무엇이 운영자 몫인지는 README_prep 3.1절).
#   - 배터리는 짝이 끝날 때마다(마지막 짝 포함) 읽는다. 40 % 미만이면 다음 짝을 돌지 않는다(D3).
#   - 쓰로틀 비트를 보면 그 앞 묶음(짝)에 D6 메모를 남기고 멈춘다(판정이 그 묶음과 그 뒤를 버린다).
# 다르게: TAG=.. RVIZ=0 DRY=1(명령만 출력. 로봇 · ROS 없이 순서 확인) SSH_MUX=0 OVER_SLOW_STOP=0(사용자가 말할 때만)
# 결과: ../robot/<TAG>(bag, launch 로그, cpu), ../runs/legs_<TAG>.csv · notes_<TAG>.csv · run_<TAG>.log
set -uo pipefail
R=${ROBOT_HOST:-pinky@192.168.0.201}
NS=${NS:-pode2}
STACK=${STACK:-}
TAG=${TAG:-1208_${STACK}}
DRY=${DRY:-0}
RVIZ=${RVIZ:-1}
SSH_MUX=${SSH_MUX-1}
OVER_SLOW_STOP=${OVER_SLOW_STOP-1}
REDO_MAX=2            # 스택마다 다시 돌기 짝 수(5절)
BATT_START=50         # D3
BATT_STOP=40
TAPE_TOL=0.05         # D2
SPEED=0.12
LEG_TIMEOUT_S=120     # 2.3절. 로봇 쪽 goal 시간 제한
LINK_MISS=3           # goal 도중 ping이 잇달아 이만큼 안 되면 연결이 끊긴 것으로 본다
here=$(dirname "$(readlink -f "$0")")
plan=$(dirname "$here")
REPO=$(cd "$here/../../../.." && pwd)
out="$plan/robot"
runs="$plan/runs"
log="$runs/run_$TAG.log"
legs="$runs/legs_$TAG.csv"
notes="$runs/notes_$TAG.csv"

L1=FollowPathMPPI
G=FollowPathMPPI_G
RPP=FollowPathGoal
MPPI_CTLS=("$L1" "$G")
SX=0.12; SY=0.10      # 출발 P-1
AX=0.18; AY=0.62      # O_OUT
BX=0.64; BY=0.24      # E-3

case $STACK in
  A1|B2) PAIRS=(R C R C R C) ;;
  B1|A2) PAIRS=(C R C R C R) ;;
  *) echo "bad STACK: use A1, B1, B2 or A2"; exit 2 ;;
esac
case $STACK in A*) REGEN=0; REGEN_PY=False ;; B*) REGEN=1; REGEN_PY=True ;; esac
RHOST=${R#*@}
[[ $DRY == 0 || $DRY == 1 ]] || { echo "bad DRY: $DRY"; exit 2; }
[[ $RVIZ == 0 || $RVIZ == 1 ]] || { echo "bad RVIZ: $RVIZ"; exit 2; }
[[ $SSH_MUX == 0 || $SSH_MUX == 1 ]] || { echo "bad SSH_MUX: $SSH_MUX"; exit 2; }
[[ $OVER_SLOW_STOP == 0 || $OVER_SLOW_STOP == 1 ]] || { echo "bad OVER_SLOW_STOP: $OVER_SLOW_STOP"; exit 2; }
[[ $NS =~ ^[a-z_][a-z0-9_]*$ ]] || { echo "bad NS: $NS"; exit 2; }
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
dry() { [ "$DRY" = 1 ]; }

say() { if dry; then echo "$*"; else echo "$(date +%T) $*" | tee -a "$log"; fi; }
die() { say "멈춤: $*"; exit 1; }
mux=()
[ "$SSH_MUX" = 0 ] || mux=(-o ControlMaster=auto -o "ControlPath=${XDG_RUNTIME_DIR:-/tmp}/tt74_r1_%C" -o ControlPersist=60)
rs() {
  if dry; then echo "[robot] $1"; return 0; fi
  ssh "${mux[@]}" -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 "$R" "cd ~/nav2fleet_real || exit 1; $1"
}
pc() {
  if dry; then echo "[pc] $*"; return 0; fi
  "$@"
}
quiet() {
  if dry; then echo "[pc] $*"; return 0; fi
  "$@" > /dev/null
}
pause() { dry || sleep "$1"; }
# 운영자 입력 한 줄. 미리 돌리기는 묻는 말만 낸다
ask() {
  local reply=
  if dry; then echo "[운영자] $1"; REPLY=; return 0; fi
  printf '%s ' "$1" >&2
  IFS= read -r -u 3 reply || reply=
  REPLY=$reply
}
stop_watches() {  # 원본 그대로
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

# ---- 시작 전 확인 ----
if ! dry; then
  # 운영자 입력은 터미널에서 읽는다(ros2 명령이 표준 입력을 먹지 않게). TT74_INPUT은 시험용
  exec 3< "${TT74_INPUT:-/dev/tty}" || { echo "운영자 입력(${TT74_INPUT:-/dev/tty})을 열지 못했다"; exit 2; }
  rs true || die "로봇 $R에 ssh가 안 된다"
  ss -lun | grep -q ':11811 ' || die "PC 디스커버리 서버(11811)가 없다. tools/real_pode/discovery_server.sh 먼저"
  rs '[ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null' && die "로봇에서 launch가 이미 돈다(stop.sh 먼저)"
  rs "[ ! -e bags/$TAG ]" || die "로봇에 bags/$TAG가 이미 있다. TAG를 바꾼다"
  [ ! -e "$out/$TAG" ] && [ ! -e "$legs" ] || die "PC에 $out/$TAG 또는 $legs가 이미 있다. TAG를 바꾼다"
  mkdir -p "$out" "$runs"
  SUPER=1 source "$REPO/tools/real_pode/pc_env.sh" || die "pc_env.sh"
  echo "pc_time,tag,stack,idx,pair,controller,leg,goal_x,goal_y,cli_s,status,counted,watch,redo_of" > "$legs"
  echo "pc_time,tag,stack,pair,legs,code,text" > "$notes"
fi
say "== $TAG 시작: 스택 $STACK($([ $REGEN = 1 ] && echo '후보 (나) regen 켬' || echo '후보 (가) regen 끔')) $NS 속도 $SPEED, 짝 ${PAIRS[*]} (DRY=$DRY)"
[ "$OVER_SLOW_STOP" = 1 ] || say "!!! 50 ms 초과에 멈추지 않는다(OVER_SLOW_STOP=0). 기준 0절 10번은 멈춤이다. 사용자 결정이 있을 때만 !!!"
dry || say "로봇 코드: $(rs 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')"
say "throttle 시작: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"

# ---- controller 고르기: 구간 사이에만 ----
select_ctl() {
  say "고름: $1"
  quiet timeout 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local \
    --qos-reliability reliable "/$NS/controller_selector" std_msgs/msg/String "{data: $1}" \
    || die "controller_selector에 $1을 보내지 못했다"
  pause 2
}

# ---- 한 구간 ----
idx=0
last_watch=ok
quat() { python3 -c "import math; a=math.atan2($4-$2,$3-$1)/2; print(round(math.sin(a),6), round(math.cos(a),6))"; }
leg() {  # 짝 controller 이름 시작x 시작y 끝x 끝y 셈(1/0) 다시돌기대상
  local pair=$1 ctl=$2 name=$3 counted=$8 redo_of=${9:-} qz qw t0 t1 res st secs watch=ok c
  read -r qz qw < <(quat "$4" "$5" "$6" "$7")
  [ -n "${qw:-}" ] || die "quaternion failed"
  local goal="{pose: {header: {frame_id: map}, pose: {position: {x: $6, y: $7}, orientation: {z: $qz, w: $qw}}}}"
  say "구간 $idx 짝 $pair $ctl $name -> ($6, $7)"
  local glog="logs/goal_${TAG}_$idx.log"
  local gcmd="SUPER=1 source env.sh > /dev/null || exit 1; setsid -w env --default-signal=INT timeout -s INT -k 10 $LEG_TIMEOUT_S ros2 action send_goal /$NS/navigate_to_pose nav2_msgs/action/NavigateToPose '$goal' > $glog 2>&1 < /dev/null; cat $glog"
  if dry; then
    for c in "${MPPI_CTLS[@]}"; do echo "[pc] 지켜봄: ros2 topic echo --once /$NS/$c/compute_ms std_msgs/msg/Float32"; done
    rs "$gcmd"
    echo "[pc] goal 도중 1 s마다 ping $RHOST(${LINK_MISS}번 잇달아 안 되면 바퀴를 손으로 멈추라고 찍고 스택을 멈춘다)"
    idx=$((idx + 1)); last_watch=ok; return 0
  fi
  local tmp; tmp=$(mktemp -d)
  local pids=()
  for c in "${MPPI_CTLS[@]}"; do
    timeout --foreground -s INT $((LEG_TIMEOUT_S + 30)) ros2 topic echo --once "/$NS/$c/compute_ms" std_msgs/msg/Float32 \
      > "$tmp/$c" 2>&1 &
    pids+=($!)
  done
  t0=$(date +%s.%N)
  rs "$gcmd" > "$tmp/goal" 2>&1 &
  local gp=$! miss=0 grc t_end=$((SECONDS + LEG_TIMEOUT_S + 30))
  while kill -0 "$gp" 2> /dev/null; do
    sleep 1
    if ping -c 1 -W 1 "$RHOST" > /dev/null 2>&1; then miss=0; else miss=$((miss + 1)); fi
    if [ $miss -ge $LINK_MISS ] || [ $SECONDS -ge $t_end ]; then
      pkill -P "$gp" 2> /dev/null; kill "$gp" 2> /dev/null
      stop_watches "${pids[@]}"
      lost_row "$pair" "$ctl" "$name" "$6" "$7" "$counted" "$redo_of"
      link_lost "구간 $idx: ping $miss번 잇달아 실패 또는 goal이 $((LEG_TIMEOUT_S + 30)) s 넘게 끝나지 않음"
    fi
  done
  wait "$gp"; grc=$?
  t1=$(date +%s.%N)
  res=$(cat "$tmp/goal")
  if [ "$grc" = 255 ]; then
    stop_watches "${pids[@]}"
    lost_row "$pair" "$ctl" "$name" "$6" "$7" "$counted" "$redo_of"
    link_lost "구간 $idx: ssh가 끊겼다(끝 코드 255)"
  fi
  st=$(sed -n 's/.*Goal finished with status: \([A-Z_]*\).*/\1/p' <<<"$res" | tail -1)
  [ -n "$st" ] || st=$(grep -q rejected <<<"$res" && echo REJECTED || echo NO_RESULT)
  secs=$(printf '%.1f' "$(echo "$t1 - $t0" | bc)")
  stop_watches "${pids[@]}"
  for c in "${MPPI_CTLS[@]}"; do
    if grep -q "data:" "$tmp/$c"; then [ "$c" = "$ctl" ] || watch="extra:$c"
    elif [ "$c" = "$ctl" ]; then watch="missing:$c"; fi
  done
  rm -rf -- "$tmp"
  echo "$(date +%T),$TAG,$STACK,$idx,$pair,$ctl,$name,$6,$7,$secs,$st,$counted,$watch,$redo_of" >> "$legs"
  say "구간 $idx 끝: $secs s $st (compute_ms 확인 $watch)"
  idx=$((idx + 1))
  last_watch=$watch
  # 실패한 구간은 버리지 않는다(5절). 로봇이 구간 끝에 없으니 스택을 멈춘다
  [ "$st" = SUCCEEDED ] || die "구간 $((idx - 1))이 $st(후보 구간이면 S1 실패로 센다)"
}

# ---- 짝 하나: 두 구간 뒤 운영자 메모. D1 · D4 · D5면 다시 돌기에 올린다 ----
redo=()
pair_run() {  # 짝이름 controller 다시돌기대상
  local p=$1 ctl=$2 of=${3:-} first=$idx w1 w2 code text want=
  leg "$p" "$ctl" to_e3 "$AX" "$AY" "$BX" "$BY" 1 "$of"; w1=$last_watch
  pause 2
  leg "$p" "$ctl" to_oout "$BX" "$BY" "$AX" "$AY" 1 "$of"; w2=$last_watch
  pause 2
  local legs_of="$first;$((first + 1))"
  last_pair=$p; last_legs=$legs_of
  if [ "$w1$w2" != okok ]; then
    say "D5: 짝 $p 구간 $legs_of 고른 controller와 compute_ms가 맞지 않는다($w1 $w2)"
    want=D5
  fi
  while :; do
    ask "짝 $p($ctl) 메모. '코드 설명' 한 줄씩(S2 접촉 · S4 개입 · D1 위치 깨짐 · D4 외부 원인 · N 기타), 빈 줄이면 끝:"
    [ -n "$REPLY" ] || break
    code=${REPLY%% *}; text=${REPLY#"$code"}; text=${text# }
    case $code in S2|S4|D1|D4|N) ;; *) say "모르는 코드 $code(S2 · S4 · D1 · D4 · N만)"; continue ;; esac
    text=${text//,/;}
    echo "$(date +%T),$TAG,$STACK,$p,$legs_of,$code,$text" >> "$notes"
    say "메모 짝 $p 구간 $legs_of: $code $text"
    case $code in D1|D4) want=${want:-$code} ;; esac
  done
  if [ -n "$want" ]; then
    if [ -n "$of" ]; then say "짝 $p는 이미 다시 돌기다. 더 돌지 않는다($want)"
    elif [ ${#redo[@]} -lt $REDO_MAX ]; then redo+=("$p:$ctl"); say "다시 돌기에 올림: 짝 $p $ctl($want)"
    else say "다시 돌기 ${REDO_MAX}짝을 다 썼다. 짝 $p는 다시 돌지 않는다($want)"; fi
  fi
}

# ---- 연결이 끊김: 로봇은 goal 시간 제한이 멈춘다. 운영자가 바퀴를 멈춘다 ----
# 끝을 모르는 구간도 행으로 남긴다(분석이 앞 구간을 그대로 판정하게). 인자: 짝 controller 이름 x y 셈 다시돌기대상
lost_row() {
  echo "$(date +%T),$TAG,$STACK,$idx,$1,$2,$3,$4,$5,,LINK_LOST,$6,link_lost,$7" >> "$legs"
}
link_lost() {
  say "!!! 로봇 연결이 끊겼다($1). 로봇은 구간 시간 제한(${LEG_TIMEOUT_S} s) 안에 스스로 goal을 취소한다. 지금 바퀴를 손으로 멈춰라(1.5절) !!!"
  die "연결 끊김: 이 스택을 멈춘다(연결이 돌아오면 stop.sh로 내렸는지 확인)"
}

# ---- 묶음 사이 확인: 쓰로틀(D6) · 50 ms 초과(C1) ----
last_pair=0; last_legs=0   # 쓰로틀을 본 앞 묶음(처음엔 출발 구간)
health() {
  local th over
  th=$(rs 'vcgencmd get_throttled' | sed -n 's/.*throttled=\(0x[0-9a-fA-F]*\).*/\1/p')
  over=$(rs 'grep -cE "timing FollowPathMPPI(_G)?: .*over_slow=[1-9]" "$(ls -t logs/launch_*.log | head -1)"')
  dry && return 0
  say "확인: throttled=$th, 50 ms 넘은 창 ${over:-?}개, 온도 $(rs 'vcgencmd measure_temp')"
  if ! { [ -n "$th" ] && (( (th & 0xF) == 0 )); }; then
    echo "$(date +%T),$TAG,$STACK,$last_pair,$last_legs,D6,throttled=$th" >> "$notes"
    die "지금 쓰로틀 비트가 켜졌다($th, D6: 짝 $last_pair 구간 $last_legs와 그 뒤를 버린다. 식힌 뒤 스택을 다시 띄워 남은 짝)"
  fi
  if [ "${over:-1}" != 0 ]; then
    [ "$OVER_SLOW_STOP" = 1 ] && die "MPPI 호출이 50 ms를 넘었다(over_slow 창 ${over:-?}개, C1 미달: 그 후보 탈락)"
    say "기록: MPPI 호출이 50 ms를 넘었다(OVER_SLOW_STOP=0이라 계속 간다)"
  fi
}

# ---- 짝이 끝날 때마다 배터리(D3). 남은 짝이 있으면(1) 다음 짝을 돌지 않는다 ----
batt_after() {
  local b
  if dry; then echo "[pc] ros2 topic echo /$NS/battery/percent --once (짝 뒤, ${BATT_STOP} % 미만이면 다음 짝을 돌지 않음)"; return 0; fi
  b=$(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2> /dev/null | head -1)
  say "배터리(짝 뒤): ${b:-?}"
  [ -n "$b" ] && awk -v b="$b" -v m="$BATT_STOP" 'BEGIN{exit !(b < m)}' || return 0
  [ "$1" = 1 ] && die "배터리 $b가 ${BATT_STOP} % 미만이다(D3: 남은 짝은 충전 뒤 TAG=${TAG}_r로)"
  say "D3: 배터리 $b가 ${BATT_STOP} % 미만이다. 남은 짝이 없어 줄자 확인 뒤 내린다"
}

# ---- 줄자 확인(D2): 내리기 전, 로봇이 O_OUT에 선 채로 ----
tape_check() {
  local tx ty ax ay
  if dry; then
    echo "[운영자] 줄자: O_OUT 십자 대비 로봇 중심 x y (cm, 예: 1.5 -0.5)"
    echo "[pc] timeout 10 ros2 topic echo /$NS/amcl_pose --once --field pose.pose.position"
    return 0
  fi
  ask "줄자: O_OUT($AX, $AY) 십자 대비 로봇 중심 x y (cm, 예: 1.5 -0.5. 못 쟀으면 빈 줄):"
  read -r tx ty _ <<<"$REPLY"
  local pos; pos=$(timeout 10 ros2 topic echo "/$NS/amcl_pose" --once --field pose.pose.position 2>&1)
  ax=$(sed -n 's/^x: *\(-\{0,1\}[0-9.eE+-]*\)$/\1/p' <<<"$pos" | head -1)
  ay=$(sed -n 's/^y: *\(-\{0,1\}[0-9.eE+-]*\)$/\1/p' <<<"$pos" | head -1)
  if ! [[ ${tx:-} =~ ^-?[0-9]+([.][0-9]+)?$ && ${ty:-} =~ ^-?[0-9]+([.][0-9]+)?$ ]]; then
    say "D2 확인 못 함: 줄자 값이 없다(입력 '${REPLY}'), amcl ($ax, $ay)"; return 0
  fi
  [ -n "$ax" ] && [ -n "$ay" ] || { say "D2 확인 못 함: amcl_pose를 받지 못했다(줄자 $tx $ty cm)"; return 0; }
  awk -v tx="$tx" -v ty="$ty" -v ax="$ax" -v ay="$ay" -v ox="$AX" -v oy="$AY" -v tol="$TAPE_TOL" 'BEGIN{
    dx = (ax - ox) - tx / 100; dy = (ay - oy) - ty / 100
    bad = (dx > tol || dx < -tol || dy > tol || dy < -tol)
    if (dx > -0.0005 && dx < 0.0005) dx = 0  # "-0.000"으로 찍히지 않게
    if (dy > -0.0005 && dy < 0.0005) dy = 0
    printf "줄자 %.3f %.3f m, amcl-십자 %.3f %.3f m, 차이 %.3f %.3f m%s\n", tx/100, ty/100, ax-ox, ay-oy, dx, dy, bad ? " D2: 0.05 m 넘음 -> 이 스택 전부 버리고 한 번 다시 돈다" : " (0.05 m 안)"
  }' | while IFS= read -r line; do say "$line"; done
}

# ---- 끝낼 때 (Ctrl+C, 실패 포함) ----
started=0
cleanup() {
  trap - EXIT
  trap '' INT TERM
  [ $started = 1 ] || return
  dry || echo "정리 중에는 Ctrl+C가 듣지 않는다"
  say "== 내리는 중: RPP로 되돌리고 Nav2 PAUSE(요약 줄), 스택 정지"
  quiet timeout -k 5 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local \
    --qos-reliability reliable "/$NS/controller_selector" std_msgs/msg/String "{data: $RPP}"
  quiet timeout -k 5 30 ros2 service call "/$NS/lifecycle_manager_navigation/manage_nodes" \
    nav2_msgs/srv/ManageLifecycleNodes "{command: 1}" || say "PAUSE 실패: 요약 줄이 없을 수 있다"
  pause 3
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
  [ "$SSH_MUX" = 0 ] || dry || ssh "${mux[@]}" -O exit "$R" 2> /dev/null
  dry || cp -f "$out/$(basename "$launch")" "$out/launch_$TAG.log" 2> /dev/null
  say "가져온 곳: $out ($(basename "$launch") -> launch_$TAG.log)"
  dry || grep -E "delay_comp |delay_comp_settle |timing_total" "$out/launch_$TAG.log" 2> /dev/null \
    | sed -E 's/.*controller_server\]: //' | while IFS= read -r line; do say "요약: $line"; done
  say "== 기록(판정은 tt74_judge.py가 스택 넷을 모아 낸다)"
  pc python3 "$REPO/tools/mppi_timing/timing_report.py" --bag "$out/$TAG" --controller "$G" \
    --max-p95 25 --max-over-slow 0 || say "timing_report: 상한을 넘었거나 읽지 못했다"
}
trap cleanup EXIT
trap 'say "Ctrl+C"; exit 130' INT TERM

# ---- 기록 켜기 ----
rs "rm -f logs/cpu_$TAG.pid" || die "로봇의 옛 pid 파일을 지우지 못했다"
started=1
rs "BAG_MPPI_G=1 BAG_MPPI_DIAG=1 ./bag_record.sh start $NS $TAG" || die "판 bag을 켜지 못했다"
cpu_flags="--all --split"
if ! dry; then
  cpu_flags=$(rs 'python3 cpu_log.py --help 2>&1 | grep -q -- --all && echo "--all --split"; true') \
    || die "로봇의 cpu_log.py를 확인하지 못했다"
  [ -n "$cpu_flags" ] || say "로봇의 cpu_log.py가 옛 판이라 --all --split 없이 켠다"
fi
rs "setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_$TAG.csv --interval 1 $cpu_flags --match component_container --match pode_fsm > logs/cpu_$TAG.log 2>&1 < /dev/null &
    echo \$! > logs/cpu_$TAG.pid" || die "CPU 기록을 켜지 못했다"

# ---- 띄우기(2.2절) ----
rs "MPPI_G=1 MPPI_G_SETTLE=1 MPPI_G_REGEN=$REGEN ./start.sh $NS $SX $SY 1.5708 $SPEED" || die "start.sh 실패"
if [ "$RVIZ" = 1 ]; then
  if dry; then echo "[pc] RVIZ_MPPI=1 $REPO/tools/real_pode/rviz_pc.sh $NS &"
  else RVIZ_MPPI=1 setsid "$REPO/tools/real_pode/rviz_pc.sh" "$NS" > "$runs/rviz_$TAG.log" 2>&1 < /dev/null &
    say "RViz: $runs/rviz_$TAG.log (판이 끝나도 남는다. 창을 닫아 끈다)"
  fi
fi

# ---- 준비: Nav2 IDLE, launch 로그 줄, controller 목록, 트리, 2.2절 파라미터 셋, 배터리(D3) ----
param_is() {  # 노드 이름 기대(True/False)
  local got
  if dry; then echo "[pc] ros2 param get /$NS/controller_server $1 (기대 $2)"; return 0; fi
  got=$(timeout 15 ros2 param get "/$NS/controller_server" "$1" 2>&1)
  say "파라미터 $1: $got"
  grep -qx "Boolean value is: $2" <<<"$got" || die "2.2절 파라미터가 다르다: $1 기대 $2(이 스택은 돌지 않는다)"
}
say "Nav2가 뜨기를 기다린다(최대 180 s)"
if dry; then
  echo "[pc] ros2 topic echo /$NS/state --once (IDLE까지)"
  echo "[robot] grep 'MPPI G on' · 'MPPI G settle on' · 'MPPI G regen on'(B만 있음) 최신 launch 로그"
  echo "[pc] ros2 param get /$NS/controller_server controller_plugins ($L1, $G 포함)"
  echo "[pc] ros2 param get /$NS/bt_navigator default_nav_to_pose_bt_xml (nav2_tree_mppi 아님)"
else
  ok=0; st=
  end=$((SECONDS + 180))
  while [ $SECONDS -lt $end ]; do
    st=$(timeout 8 ros2 topic echo "/$NS/state" --once --qos-reliability best_effort --field state 2> /dev/null | head -1)
    rs 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && die "launch 로그에 실패 줄이 있다"
    [ "$st" = IDLE ] && { ok=1; break; }
    sleep 5
  done
  [ $ok = 1 ] || die "180 s 안에 IDLE이 되지 않았다. 마지막 상태: ${st:-없음}"
  rs 'grep -q "MPPI G on" "$(ls -t logs/launch_*.log | head -1)"' || die "launch 로그에 MPPI G on 줄이 없다"
  rs 'grep -q "MPPI G settle on" "$(ls -t logs/launch_*.log | head -1)"' || die "launch 로그에 MPPI G settle on 줄이 없다"
  if [ "$REGEN" = 1 ]; then
    rs 'grep -q "MPPI G regen on" "$(ls -t logs/launch_*.log | head -1)"' || die "launch 로그에 MPPI G regen on 줄이 없다"
  else
    rs 'grep -q "MPPI G regen on" "$(ls -t logs/launch_*.log | head -1)"' && die "regen 끔 스택인데 launch 로그에 MPPI G regen on 줄이 있다"
  fi
  plugins=$(timeout 15 ros2 param get "/$NS/controller_server" controller_plugins 2>&1)
  say "controller: $plugins"
  grep -q "'$L1'" <<<"$plugins" && grep -q "'$G'" <<<"$plugins" || die "controller 목록에 $L1 · $G가 없다"
  tree=$(timeout 15 ros2 param get "/$NS/bt_navigator" default_nav_to_pose_bt_xml 2>&1)
  say "트리: $tree"
  grep -q "String value is:" <<<"$tree" || die "트리 이름을 읽지 못했다"
  grep -q nav2_tree_mppi <<<"$tree" && die "트리가 MPPI 기본 사본이다(MPPI=1이 섞였다)"
fi
param_is "$G.delay_comp_settle_enabled" True
param_is "$G.regenerate_noises" "$REGEN_PY"
param_is "$L1.regenerate_noises" "$REGEN_PY"
say "2.2절 파라미터 확인: 정착 True, regen $REGEN_PY(두 MPPI 블록)"
if dry; then echo "[pc] ros2 topic echo /$NS/battery/percent --once (${BATT_START} % 미만이면 시작하지 않음)"
else
  b=$(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2> /dev/null | head -1)
  say "배터리 시작: ${b:-?}"
  [ -n "$b" ] || die "배터리를 읽지 못했다(D3를 볼 수 없다)"
  awk -v b="$b" -v m="$BATT_START" 'BEGIN{exit !(b < m)}' && die "배터리 $b가 ${BATT_START} % 미만이다(D3: 충전 뒤 시작)"
fi

# ---- 주행: 출발 구간(RPP, 세지 않음) 뒤 짝 여섯, 다시 돌기 ----
select_ctl "$RPP"
leg 0 "$RPP" start "$SX" "$SY" "$AX" "$AY" 0
pause 2
cur=
for i in "${!PAIRS[@]}"; do
  ctl=$RPP; [ "${PAIRS[$i]}" = C ] && ctl=$G
  health
  [ "$ctl" = "$cur" ] || { select_ctl "$ctl"; cur=$ctl; }
  pair_run $((i + 1)) "$ctl"
  more=1; [ $((i + 1)) = ${#PAIRS[@]} ] && [ ${#redo[@]} = 0 ] && more=0
  batt_after $more
done
if dry; then
  echo "[pc] 다시 돌기(있으면, ${REDO_MAX}짝까지): 같은 controller로 짝 r1, r2"
fi
for k in "${!redo[@]}"; do
  p=${redo[$k]%%:*}; ctl=${redo[$k]#*:}
  health
  [ "$ctl" = "$cur" ] || { select_ctl "$ctl"; cur=$ctl; }
  pair_run "r$((k + 1))" "$ctl" "$p"
  more=1; [ $((k + 1)) = ${#redo[@]} ] && more=0
  batt_after $more
done
health  # 마지막 짝(다시 돌기 포함) 뒤 쓰로틀도 D6 메모로
say "$TAG 끝: 짝 ${#PAIRS[@]}개와 다시 돌기 ${#redo[@]}짝 모두 SUCCEEDED"
pause 12  # TimingShim 요약 창 하나가 더 지나게
tape_check
exit 0
