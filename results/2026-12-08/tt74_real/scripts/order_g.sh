#!/usr/bin/env bash
# MPPI 지연 보상 G로 주문 한 건 실물 확인 판(pode2). 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓은 뒤 PC에서:  order_g.sh
# 틀은 12-02 RL 주문 판(results/2026-12-02/rl_real/scripts/up.sh · order.sh · down.sh)과 같다:
#   로봇만 실물(DOCK_STUB=1), central · 팔은 가짜, 도킹은 PC 대역. 주문 R-001 한 건(관제를 띄운 20 s 뒤).
# 다른 점: MPPI_G=1로 띄우고 controller_selector를 FollowPathMPPI_G로 바꾼다.
#   G가 모는 것은 Nav2 goal 구간뿐이다(고정 경로 · 후진 · 도킹은 pode_fsm이 RPP 계열로 몬다).
# 주문이 끝나 로봇이 P-1에 서면 Ctrl+C로 끝낸다. 끝낼 때(실패 포함) Nav2 PAUSE 뒤 바로 내리고 기록을 가져온다.
# 다르게: TAG=.. RVIZ=0 DRY=1(명령만 출력) WS=<PC 관제 작업공간> order_g.sh [시나리오 yaml]
# 12-04 CPU 줄이기 사본(원본 exp/mppi-0b6-2026-12-03 642a6ac2 results/2026-12-03/mppi_0b6/real_plan/scripts/order_g.sh).
#   바꾼 것: 저장소 · g_valid.py 자리, 선택 옵션 BAG_LEAN · CPU_LOG. 옵션을 주지 않으면 로봇에 보내는 명령은 원본과 같다.
#   계획: docs/cpu_trim_plan_2026-12-04.md
# 12-08 TT-74 사본(원본 exp/cpu-trim-2026-12-04 0747a19c 같은 경로). 바꾼 것(기준 docs/tt74_real_criteria_2026-12-07.md 7절 P5):
#   - MPPI_G_SETTLE · MPPI_G_REGEN(1 · 빈 값 · 0)을 start.sh 줄에 넘긴다. 주지 않으면 로봇 명령은 12-04 사본과 같다.
#   - MPPI_G_SETTLE를 주면 뜬 뒤 2.2절 파라미터 셋을 ros2 param get으로 확인하고, 다르면 돌지 않는다.
#   - g_valid.py는 results/2026-12-03/mppi_0b6/sim/g_valid.py를 쓴다. 스택 하나에 주문 넷은 tt74_order.sh가 부른다.
#   - 가져온 launch 로그를 robot/launch_<TAG>.log로도 둔다(tt74_analyze.py가 그 이름으로 읽는다).
#   - ORDER_GUARD_S=<120 ~ 3600>(기본 빈 값 = 끔): 뜬 뒤 로봇에서 그 시간 뒤 Nav2 PAUSE와 stop.sh를 스스로 하는
#     시간 제한을 켠다(SSH가 끊겨도 로봇에서 끝난다). 판이 정상으로 끝나면 내릴 때 끈다.
#   - LINK_WATCH=1(기본 0 = 끔): 주문 도중 PC에서 1 s마다 로봇에 ping, 3번 잇달아 안 되면 바퀴를 손으로 멈추라고
#     크게 찍고 판을 멈춘다. 둘 다 주지 않으면 로봇 명령과 감시는 12-04 사본과 같다.
set -uo pipefail
R=${ROBOT_HOST:-pinky@192.168.0.201}
NS=${NS:-pode2}
TAG=${TAG:-1203_g_order}
DRY=${DRY:-0}
RVIZ=${RVIZ:-1}
WS=${WS:-$HOME/gg_build/real-tc}
# 1(기본): MPPI 호출이 50 ms를 넘으면 판을 멈춘다. 0: 적기만 하고 계속 간다(12-03 사용자 결정으로 한 판)
OVER_SLOW_STOP=${OVER_SLOW_STOP-1}
MAIN=$$
# BAG 1(기본): 로봇 bag을 켠다. 0: 끈다(CPU 견줌용). CTL G(기본) | RPP: Nav2 goal 구간을 모는 controller(스택은 같다)
BAG=${BAG-1}
CTL=${CTL-G}
# SSH_MUX 0(기본): 로봇에 물을 때마다 새로 접속한다. 1: 접속 하나를 계속 쓴다(감시 접속이 로봇 CPU를 치는지 가리기용)
SSH_MUX=${SSH_MUX-0}
# 감시 간격(s). 5 ~ 15만 받는다
WATCH_S=${WATCH_S-15}
# BAG_LEAN 0(기본): 로봇 bag 토픽은 원본과 같다. 1: bag_record.sh BAG_LEAN=1(scan · particle_cloud 뺌)로 켜고
#   BAG_MPPI_DIAG(local costmap · footprint)도 뺀다. BAG=1이어야 한다
BAG_LEAN=${BAG_LEAN-0}
# CPU_LOG 1(기본): 로봇에서 cpu_log.py를 함께 돌린다. 0: 돌리지 않는다(top 기록은 그대로)
CPU_LOG=${CPU_LOG-1}
# MPPI_G_SETTLE · MPPI_G_REGEN: 1 · 0 · 빈 값. 비면 start.sh에 넘기지 않는다(12-04 사본과 같다)
MPPI_G_SETTLE=${MPPI_G_SETTLE-}
MPPI_G_REGEN=${MPPI_G_REGEN-}
ORDER_GUARD_S=${ORDER_GUARD_S-}
LINK_WATCH=${LINK_WATCH-0}
LINK_MISS=3
RHOST=${R#*@}
here=$(dirname "$(readlink -f "$0")")
plan=$(dirname "$here")
REPO=$(cd "$here/../../../.." && pwd)
SC=${1:-$REPO/results/2026-11-26/scenario/real_one_order_pode2.yaml}
out="$plan/robot"
runs="$plan/runs"
log="$runs/run_$TAG.log"
L1=FollowPathMPPI
G=FollowPathMPPI_G
RPP=FollowPathGoal
SEL=$G; [ "$CTL" = G ] || SEL=$RPP

[[ $DRY == 0 || $DRY == 1 ]] || { echo "bad DRY: $DRY"; exit 2; }
[[ $OVER_SLOW_STOP == 0 || $OVER_SLOW_STOP == 1 ]] || { echo "bad OVER_SLOW_STOP: $OVER_SLOW_STOP"; exit 2; }
[[ $BAG == 0 || $BAG == 1 ]] || { echo "bad BAG: $BAG"; exit 2; }
[[ $CTL == G || $CTL == RPP ]] || { echo "bad CTL: $CTL"; exit 2; }
[[ $RVIZ == 0 || $RVIZ == 1 ]] || { echo "bad RVIZ: $RVIZ"; exit 2; }
[[ $SSH_MUX == 0 || $SSH_MUX == 1 ]] || { echo "bad SSH_MUX: $SSH_MUX"; exit 2; }
[[ $WATCH_S =~ ^([5-9]|1[0-5])$ ]] || { echo "bad WATCH_S: $WATCH_S"; exit 2; }
[[ $BAG_LEAN == 0 || $BAG_LEAN == 1 ]] || { echo "bad BAG_LEAN: $BAG_LEAN"; exit 2; }
[[ -z $ORDER_GUARD_S || ( $ORDER_GUARD_S =~ ^[1-9][0-9]*$ && $ORDER_GUARD_S -ge 120 && $ORDER_GUARD_S -le 3600 ) ]] ||
  { echo "bad ORDER_GUARD_S: $ORDER_GUARD_S (120 ~ 3600 s, or empty)"; exit 2; }
[[ $LINK_WATCH == 0 || $LINK_WATCH == 1 ]] || { echo "bad LINK_WATCH: $LINK_WATCH"; exit 2; }
[[ $BAG_LEAN == 0 || $BAG == 1 ]] || { echo "BAG_LEAN=1 needs BAG=1"; exit 2; }
[[ $CPU_LOG == 0 || $CPU_LOG == 1 ]] || { echo "bad CPU_LOG: $CPU_LOG"; exit 2; }
[[ -z $MPPI_G_SETTLE || $MPPI_G_SETTLE == 0 || $MPPI_G_SETTLE == 1 ]] || { echo "bad MPPI_G_SETTLE: $MPPI_G_SETTLE"; exit 2; }
[[ -z $MPPI_G_REGEN || $MPPI_G_REGEN == 0 || $MPPI_G_REGEN == 1 ]] || { echo "bad MPPI_G_REGEN: $MPPI_G_REGEN"; exit 2; }
[[ -z $MPPI_G_REGEN || -n $MPPI_G_SETTLE ]] || { echo "MPPI_G_REGEN needs MPPI_G_SETTLE (2.2절 파라미터 확인)"; exit 2; }
[[ $NS =~ ^[a-z_][a-z0-9_]*$ ]] || { echo "bad NS: $NS"; exit 2; }
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
dry() { [ "$DRY" = 1 ]; }
say() { if dry; then echo "$*"; else echo "$(date +%T) $*" | tee -a "$log"; fi; }
die() { say "멈춤: $*"; exit 1; }
mux=()
[ "$SSH_MUX" = 0 ] || mux=(-o ControlMaster=auto -o "ControlPath=${XDG_RUNTIME_DIR:-/tmp}/order_g_%C" -o ControlPersist=60)
rs() {
  if dry; then echo "[robot] $1"; return 0; fi
  ssh "${mux[@]}" -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 "$R" "cd ~/nav2fleet_real || exit 1; $1"
}
pc() {
  if dry; then echo "[pc] $*"; return 0; fi
  "$@"
}
# 결과 폴더($out) 안의 옛 로그를 이름으로만 지운다(폴더여도 그 이름 하나만). 빈 · / 경로, 이름에 /가 든 것은 거절(1).
# 결과 폴더가 링크이거나 진짜 폴더가 아니거나 그 실제 경로가 판 폴더($plan) 실제 경로 바로 아래가 아니면 하나도 지우지
# 않고 1(링크 너머 밖의 같은 이름을 지우지 않는다). 이름마다 따로 본다(하나가 실패해도 나머지를 지운다).
# 지운 뒤에도 남아 있으면 1: 부른 쪽이 옛 로그를 쓰지 않게 한다
pc_rm_logs() {
  case "$out" in ""|/) say "!!! 결과 폴더 경로가 비었거나 /라 지우지 않는다 !!!"; return 1 ;; esac
  local n rc=0 ro rp
  if ! dry; then
    ro=$(realpath -e -- "$out" 2> /dev/null); rp=$(realpath -e -- "$plan" 2> /dev/null)
    if [ -L "$out" ] || [ ! -d "$out" ] || [ -L "$plan" ] || [ -z "$ro" ] || [ -z "$rp" ] || [ "$ro" != "$rp/${out##*/}" ]; then
      say "!!! 결과 폴더 $out이 판 폴더 안의 진짜 폴더가 아니다(링크 등). 지우지 않는다 !!!"; return 1
    fi
  fi
  for n in "$@"; do
    case "$n" in ""|.|..|*/*) say "!!! 지우지 않는 이름: '$n' !!!"; rc=1; continue ;; esac
    if dry; then echo "[pc] rm -f $out/$n"; continue; fi
    [ -e "$out/$n" ] || [ -L "$out/$n" ] || continue
    rm -rf -- "$out/$n"
    if [ -e "$out/$n" ] || [ -L "$out/$n" ]; then say "!!! 옛 $n을 지우지 못했다 !!!"; rc=1; fi
  done
  return $rc
}
quiet() {
  if dry; then echo "[pc] $*"; return 0; fi
  "$@" > /dev/null
}

# ---- 시작 전 확인 ----
[ -f "$SC" ] || { echo "시나리오 파일이 없다: $SC"; exit 2; }
if ! dry; then
  [ -f "$WS/install/setup.bash" ] || { echo "PC 관제 작업공간이 없다: $WS"; exit 2; }
  mkdir -p "$out" "$runs"
  # 결과 폴더가 링크면 띄우지 않는다: 정리의 지우기 · 가져오기가 링크 너머 밖의 같은 이름을 지우거나 덮어쓰지 않게
  [ -d "$out" ] && [ ! -L "$out" ] || { echo "결과 폴더 $out이 링크이거나 폴더가 아니다. 진짜 폴더로 고친 뒤 다시 시작한다"; exit 2; }
  rs true || die "로봇 $R에 ssh가 안 된다"
  ss -lun | grep -q ':11811 ' || die "PC 디스커버리 서버(11811)가 없다. tools/real_pode/discovery_server.sh 먼저"
  rs '[ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null' && die "로봇에서 launch가 이미 돈다(stop.sh 먼저)"
  rs "[ ! -e bags/$TAG ]" || die "로봇에 bags/$TAG가 이미 있다. TAG를 바꾼다"
  # 옛 bag_record.sh는 BAG_LEAN을 모른 채 모든 토픽을 담는다
  [ "$BAG_LEAN" = 0 ] || rs 'grep -q "BAG_LEAN" bag_record.sh' || die "로봇의 bag_record.sh가 BAG_LEAN을 모른다(이 브랜치의 tools/real_pode 배포 필요)"
  [ ! -e "$out/$TAG" ] && [ ! -e "$runs/fleet_$TAG.jsonl" ] && [ ! -e "$runs/pcbag_$TAG" ] || die "PC에 $out/$TAG, fleet_$TAG.jsonl 또는 pcbag_$TAG가 이미 있다. TAG를 바꾼다"
  SUPER=1 source "$REPO/tools/real_pode/pc_env.sh" || die "pc_env.sh"
fi
say "== $TAG 시작: $NS 주문 판(controller $CTL, 로봇 bag $BAG), 시나리오 $(basename "$SC") (DRY=$DRY)"
dry || say "로봇 코드: $(rs 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')"
[ "$OVER_SLOW_STOP" = 1 ] || say "!!! 50 ms 초과에 멈추지 않는다(OVER_SLOW_STOP=0, 사용자 결정). 쓰로틀 비트에는 멈춘다 !!!"
[ "$SSH_MUX$WATCH_S$BAG_LEAN$CPU_LOG" = 01501 ] ||
  say "CPU 옵션: SSH_MUX=$SSH_MUX WATCH_S=$WATCH_S BAG_LEAN=$BAG_LEAN CPU_LOG=$CPU_LOG"
say "throttle 시작: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"

# ---- 끝낼 때 (Ctrl+C, 실패 포함) ----
started=0
watch=()
frc=0
pcbag=
cleanup() {
  trap - EXIT
  trap '' INT TERM
  [ $started = 1 ] || return
  dry || echo "정리 중에는 Ctrl+C가 듣지 않는다"
  for p in "${watch[@]}"; do kill "$p" 2> /dev/null; done
  # DRY는 지우지 않는다: 같은 TAG로 도는 진짜 주문의 관제 pid 파일일 수 있다
  dry || rm -f "$runs/.fleet_$TAG.pid"
  say "== 내리는 중: Nav2 PAUSE(controller가 멈추고 요약 줄이 남는다) 뒤 바로 스택 정지"
  quiet timeout 10 ros2 service call "/$NS/lifecycle_manager_navigation/manage_nodes" \
    nav2_msgs/srv/ManageLifecycleNodes "{command: 1}" || say "PAUSE 실패: 요약 줄이 없을 수 있다"
  local stop_ok=1
  rs './stop.sh' 2>&1 | { dry && cat || tee -a "$log"; }
  if [ "${PIPESTATUS[0]}" != 0 ]; then
    say "stop.sh가 실패했다. 한 번 더 내린다"; rs './stop.sh' 2>&1 | tee -a "$log"
    [ "${PIPESTATUS[0]}" = 0 ] || { stop_ok=0; say "!!! 로봇에 launch 프로세스가 남았을 수 있다. 로봇을 들고 ssh로 확인한다 !!!"; }
  fi
  # 로봇 쪽 주문 시간 제한은 스택이 내려간 뒤에만 끈다. 정말 죽었을 때만 pid 파일을 지운다(남으면 다음 주문이 시작하지 않는다)
  if [ -n "$ORDER_GUARD_S" ]; then
    if [ $stop_ok = 1 ]; then
      rs "p=\$(cat logs/guard_$TAG.pid 2> /dev/null) || exit 0; kill -TERM -- -\$p 2> /dev/null; for _ in 1 2 3 4 5 6; do kill -0 \$p 2> /dev/null || { rm -f logs/guard_$TAG.pid; exit 0; }; sleep 0.5; done; exit 1" \
        || say "!!! 로봇 쪽 주문 시간 제한(logs/guard_$TAG.pid)을 끄지 못했다. 다음 주문 전에 로봇에서 끄고 pid 파일을 지운다 !!!"
    else
      say "!!! 스택이 내려갔는지 모른다. 로봇 쪽 주문 시간 제한(guard_$TAG)을 남긴다: $ORDER_GUARD_S s 안에 로봇이 스스로 PAUSE · stop.sh !!!"
    fi
  fi
  [ "$CPU_LOG" = 0 ] || rs "[ -s logs/cpu_$TAG.pid ] || exit 0; pid=\$(cat logs/cpu_$TAG.pid); kill -INT \$pid 2> /dev/null
      for _ in \$(seq 20); do kill -0 \$pid 2> /dev/null || exit 0; sleep 0.5; done; kill -TERM \$pid"
  rs "[ -s logs/top_$TAG.pid ] && kill \$(cat logs/top_$TAG.pid) 2> /dev/null"
  [ -z "$pcbag" ] || { kill -INT "$pcbag" 2> /dev/null; for _ in $(seq 30); do kill -0 "$pcbag" 2> /dev/null || break; sleep 0.1; done; if kill -0 "$pcbag" 2> /dev/null; then kill -TERM "$pcbag" 2> /dev/null; for _ in $(seq 30); do kill -0 "$pcbag" 2> /dev/null || break; sleep 0.1; done; kill -0 "$pcbag" 2> /dev/null && say "!!! PC 쪽 compute_ms 기록이 꺼지지 않았다(pid $pcbag). bag이 덜 닫혔을 수 있다 !!!"; fi; }
  [ "$BAG" = 0 ] || rs './bag_record.sh stop'
  say "throttle 끝: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"
  local launch=logs/launch_LATEST.log
  dry || launch=$(rs 'ls -t logs/launch_*.log | head -1')
  [ -n "$launch" ] || { say "!!! 로봇의 launch 로그 이름을 읽지 못했다 !!!"; launch=logs/launch_UNKNOWN.log; }
  # 옛 로컬 사본(같은 이름 · 같은 TAG)을 이 주문 로그로 쓰지 않게 먼저 지운다(가져오기가 실패하면 launch_<TAG>.log가 없다)
  local stale=0
  pc_rm_logs "$(basename "$launch")" "launch_$TAG.log" || stale=1
  if [ "$BAG" = 1 ]; then
    pc setsid -w scp -q -r "$R:nav2fleet_real/bags/$TAG" "$out/"
    pc setsid -w scp -q "$R:nav2fleet_real/logs/bag_$TAG*.log" "$out/"
  fi
  local cpu=("$R:nav2fleet_real/logs/cpu_$TAG.*")
  [ "$CPU_LOG" = 1 ] || cpu=()
  pc setsid -w scp -q "${cpu[@]}" "$R:nav2fleet_real/logs/top_$TAG.txt" "$out/"
  # launch 로그는 따로 가져와 끝 코드를 본다. 0이 아니면 받다 만 파일을 버린다
  if [ $stale = 0 ] && ! pc setsid -w scp -q "$R:nav2fleet_real/$launch" "$out/"; then
    pc_rm_logs "$(basename "$launch")" || stale=1
  fi
  # 옛 · 받다 만 로그가 남았다: 이 주문을 멈춤(끝 코드 3)으로 끝낸다(on_exit). tt74_order.sh는 정착 확인 · 다음 주문으로
  # 가지 않고, 분석은 이 줄을 보고 남은 launch_<TAG>.log를 읽지 않는다(tt74_analyze.py STALE_LOG)
  if [ $stale = 1 ]; then
    rmfail=1
    say "!!! 멈춤: PC의 옛 launch 로그를 지우지 못했다($out). 남은 launch 로그는 이 주문 것이 아닐 수 있다. 결과 폴더를 고친 뒤 다음 주문 !!!"
  fi
  if [ $stale = 0 ] && { dry || [ -s "$out/$(basename "$launch")" ]; }; then
    pc cp -f "$out/$(basename "$launch")" "$out/launch_$TAG.log" || say "launch 로그를 launch_$TAG.log로 두지 못했다"
  else
    say "!!! launch 로그를 가져오지 못했다($launch). launch_$TAG.log를 두지 않는다(정착 요약 줄을 모른다) !!!"
  fi
  say "가져온 곳: $out ($(basename "$launch") -> launch_$TAG.log)"
  dry || grep -E "timing_total|delay_comp " "$out/$(basename "$launch")" | sed -E 's/.*controller_server\]: //' | tee -a "$log"
  [ "$BAG" = 1 ] && [ "$CTL" = G ] || return 0
  say "== 기록(계산 시간. G가 Nav2 goal 구간을 몰았으면 호출 수가 0보다 크다)"
  pc python3 "$REPO/tools/mppi_timing/timing_report.py" --bag "$out/$TAG" --controller "$G" \
    --max-p95 25 --max-over-slow 0
  pc mkdir -p "$out/${TAG}_gvalid"
  pc ln -sfn "../$TAG" "$out/${TAG}_gvalid/bag"
  pc ln -sfn "../$(basename "$launch")" "$out/${TAG}_gvalid/launch_real.out"
  pc python3 "$REPO/results/2026-12-03/mppi_0b6/sim/g_valid.py" --run "$out/${TAG}_gvalid" \
    --ns "/$NS" --name "$G" --others "$L1"
}
rmfail=0
on_exit() {
  local rc=$?
  cleanup
  # 옛 launch 로그를 지우지 못했으면 정상 끝 · Ctrl+C(0 · 130)도 멈춤(3)으로 끝낸다. 다른 끝 코드는 이미 멈춤이라 그대로
  if [ "$rmfail" = 1 ] && { [ "$rc" = 0 ] || [ "$rc" = 130 ]; }; then exit 3; fi
}
trap on_exit EXIT
trap 'say "Ctrl+C"; exit 130' INT TERM

# ---- 기록 켜기 ----
# 앞 주문의 로봇 쪽 시간 제한이 남아 있으면 이 주문의 스택을 내릴 수 있다: 시작하지 않는다.
# 로봇이 none을 답했을 때만 남은 것이 없다고 본다. ssh 실패(255) · 원격 셸 실패는 "모름"이라 시작하지 않는다(3회차).
# none은 logs가 없거나, 읽히는 폴더인데 guard_*.pid가 하나도 맞지 않을 때만. logs가 폴더가 아니거나 읽히지 않으면 err(모름)
if [ -n "$ORDER_GUARD_S" ]; then
  gq='if [ ! -e logs ] && [ ! -L logs ]; then echo none; elif [ -d logs ] && [ -r logs ] && [ -x logs ]; then for f in logs/guard_*.pid; do if [ -e "$f" ] || [ -L "$f" ]; then echo left; exit 0; fi; done; echo none; else echo err; fi'
  if dry; then rs "$gq"
  else
    ga=$(rs "$gq"); grc=$?
    case "$grc:$ga" in
      0:none) ;;
      0:left) die "로봇에 남은 주문 시간 제한(logs/guard_*.pid)이 있다. 그 프로세스를 끄고 pid 파일을 지운 뒤 다시 시작한다" ;;
      *) die "로봇에 남은 주문 시간 제한(logs/guard_*.pid)이 있는지 모른다(ssh 끝 코드 $grc, 답 '$ga'). 이 주문을 띄우지 않는다. 연결을 확인하고 로봇에서 logs/guard_*.pid를 본 뒤 다시 시작한다" ;;
    esac
  fi
fi
rs "rm -f logs/cpu_$TAG.pid logs/top_$TAG.pid" || die "로봇의 옛 pid 파일을 지우지 못했다"
started=1
if [ "$BAG" = 1 ]; then
  bagopt="BAG_MPPI_G=1 BAG_MPPI_DIAG=1"
  [ "$BAG_LEAN" = 0 ] || bagopt="BAG_MPPI_G=1 BAG_LEAN=1"
  rs "$bagopt ./bag_record.sh start $NS $TAG" || die "판 bag을 켜지 못했다"
fi
# 모든 프로세스 · CPU 종류별 열은 로봇의 cpu_log.py가 새 판일 때만 켠다
cpu_flags="--all --split"
if [ "$CPU_LOG" = 1 ] && ! dry; then
  cpu_flags=$(rs 'python3 cpu_log.py --help 2>&1 | grep -q -- --all && echo "--all --split"; true') \
    || die "로봇의 cpu_log.py를 확인하지 못했다"
  [ -n "$cpu_flags" ] || say "로봇의 cpu_log.py가 옛 판이라 --all --split 없이 켠다"
fi
[ "$CPU_LOG" = 0 ] || rs "setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_$TAG.csv --interval 1 $cpu_flags --match component_container --match pode_fsm > logs/cpu_$TAG.log 2>&1 < /dev/null &
    echo \$! > logs/cpu_$TAG.pid" || die "CPU 기록을 켜지 못했다"
rs "setsid top -b -d 1 -w 512 > logs/top_$TAG.txt 2>&1 < /dev/null &
    echo \$! > logs/top_$TAG.pid" || die "top 기록을 켜지 못했다"

# ---- 띄우기: 도킹은 PC 대역, G를 더하되 트리 기본은 RPP ----
gopt="MPPI_G=1"
[ -z "$MPPI_G_SETTLE" ] || gopt+=" MPPI_G_SETTLE=$MPPI_G_SETTLE"
[ -z "$MPPI_G_REGEN" ] || gopt+=" MPPI_G_REGEN=$MPPI_G_REGEN"
rs "DOCK_STUB=1 $gopt ./start.sh $NS 0.12 0.10 1.5708" || die "start.sh 실패"
# 로봇 쪽 주문 시간 제한: SSH가 끊겨도 로봇이 그 시간 뒤 스스로 Nav2를 멈추고 스택을 내린다(새 세션, PC와 무관)
if [ -n "$ORDER_GUARD_S" ]; then
  rs "setsid bash -c 'sleep $ORDER_GUARD_S; echo guard: $ORDER_GUARD_S s; SUPER=1 source env.sh > /dev/null; timeout -k 5 20 ros2 service call /$NS/lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes \"{command: 1}\"; ./stop.sh' > logs/guard_$TAG.log 2>&1 < /dev/null & echo \$! > logs/guard_$TAG.pid; sleep 1; kill -0 \$(cat logs/guard_$TAG.pid)" \
    || die "로봇 쪽 주문 시간 제한을 켜지 못했다"
  say "로봇 쪽 주문 시간 제한: $ORDER_GUARD_S s 뒤 로봇이 스스로 Nav2 PAUSE · stop.sh"
fi
if [ "$RVIZ" = 1 ]; then
  if dry; then echo "[pc] RVIZ_MPPI=1 $REPO/tools/real_pode/rviz_pc.sh $NS &"
  else RVIZ_MPPI=1 setsid "$REPO/tools/real_pode/rviz_pc.sh" "$NS" > "$runs/rviz_$TAG.log" 2>&1 < /dev/null &
    say "RViz: $runs/rviz_$TAG.log (판이 끝나도 남는다. 창을 닫아 끈다)"
  fi
fi

say "Nav2가 뜨기를 기다린다(최대 180 s)"
if dry; then
  echo "[pc] ros2 topic echo /$NS/state --once (IDLE까지)"
  echo "[robot] grep 'MPPI G on' 최신 launch 로그"
  echo "[pc] ros2 param get /$NS/controller_server controller_plugins ($G 포함)"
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
  plugins=$(timeout 15 ros2 param get "/$NS/controller_server" controller_plugins 2>&1)
  say "controller: $plugins"
  grep -q "'$G'" <<<"$plugins" || die "controller 목록에 $G가 없다"
  tree=$(timeout 15 ros2 param get "/$NS/bt_navigator" default_nav_to_pose_bt_xml 2>&1)
  say "트리: $tree"
  grep -q "String value is:" <<<"$tree" || die "트리 이름을 읽지 못했다"
  grep -q nav2_tree_mppi <<<"$tree" && die "트리가 MPPI 기본 사본이다(MPPI=1이 섞였다)"
  say "배터리: $(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2>&1 | head -1)"
fi
# ---- 2.2절 파라미터 확인(MPPI_G_SETTLE를 줬을 때): 정착 · regen 값이 다르면 돌지 않는다 ----
param_is() {  # 이름 기대(True/False)
  local got
  if dry; then echo "[pc] ros2 param get /$NS/controller_server $1 (기대 $2)"; return 0; fi
  got=$(timeout 15 ros2 param get "/$NS/controller_server" "$1" 2>&1)
  say "파라미터 $1: $got"
  grep -qx "Boolean value is: $2" <<<"$got" || die "2.2절 파라미터가 다르다: $1 기대 $2(이 스택은 돌지 않는다)"
}
if [ -n "$MPPI_G_SETTLE" ]; then
  want_s=False; [ "$MPPI_G_SETTLE" = 1 ] && want_s=True
  want_r=False; [ "${MPPI_G_REGEN:-0}" = 1 ] && want_r=True
  param_is "$G.delay_comp_settle_enabled" "$want_s"
  param_is "$G.regenerate_noises" "$want_r"
  param_is "$L1.regenerate_noises" "$want_r"
  say "2.2절 파라미터 확인: 정착 $want_s, regen $want_r(두 MPPI 블록)"
fi

# ---- G로 바꾸기: 행동 트리의 구독자를 기다려 보낸다. 남는 메시지(transient_local)를 트리가 Nav2 goal마다 읽는다 ----
# PC에서 compute_ms만 따로 받는다(로봇 bag을 꺼도 호출 시각이 남는다)
if dry; then echo "[pc] ros2 bag record -o $runs/pcbag_$TAG /$NS/$G/compute_ms /$NS/$L1/compute_ms &"
else
  setsid env --default-signal=INT ros2 bag record -o "$runs/pcbag_$TAG" "/$NS/$G/compute_ms" "/$NS/$L1/compute_ms" > "$runs/pcbag_$TAG.log" 2>&1 < /dev/null &
  pcbag=$!
  sleep 1
  kill -0 "$pcbag" 2> /dev/null || die "PC 쪽 compute_ms 기록을 켜지 못했다($runs/pcbag_$TAG.log)"
fi
say "고름: $SEL"
quiet timeout 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local --qos-reliability reliable "/$NS/controller_selector" std_msgs/msg/String "{data: $SEL}" || die "controller_selector에 $SEL을 보내지 못했다"

# ---- 지켜보기: G가 실제로 도는지(compute_ms 첫 메시지), 쓰로틀 비트와 50 ms 넘는 호출(15 s마다. 켜지면 판을 멈춘다) ----
# 판을 멈춘다: 관제 launch와 이 스크립트에만 INT를 보낸다
stop_run() {
  local f
  f=$(cat "$runs/.fleet_$TAG.pid" 2> /dev/null)
  [ -n "$f" ] && kill -INT "$f" 2> /dev/null
  kill -INT "$MAIN" 2> /dev/null
}
# over_slow는 로그의 창 줄로 본다. 구간 끝의 초과는 다음 G 구간이 시작돼야 창 줄이 찍힌다(판 뒤 timing_report가 모두 센다)
health_watch() {
  local th over seen=0 miss=0
  while sleep "$WATCH_S"; do
    th=$(rs 'vcgencmd get_throttled' | sed -n 's/.*throttled=\(0x[0-9a-fA-F]*\).*/\1/p')
    if [ -n "$th" ] && (( (th & 0xF) != 0 )); then say "멈춤: 지금 쓰로틀 비트가 켜졌다($th)"; stop_run; return; fi
    over=$(rs 'grep -cE "timing FollowPathMPPI(_G)?: .*over_slow=[1-9]" "$(ls -t logs/launch_*.log | head -1)"')
    if [ -n "$over" ] && [ "$over" != 0 ] && [ "$over" != "$seen" ]; then
      seen=$over
      if [ "$OVER_SLOW_STOP" = 1 ]; then
        say "멈춤: MPPI 호출이 50 ms를 넘었다(over_slow 창 $over개)"; stop_run; return
      fi
      say "기록: MPPI 호출이 50 ms를 넘었다(over_slow 창 $over개). OVER_SLOW_STOP=0이라 계속 간다"
    fi
    if [ -z "$th" ] || [ -z "$over" ]; then
      miss=$((miss + 1))
      if [ $miss -ge 3 ]; then say "멈춤: 감시가 로봇 답을 세 번 잇달아 받지 못했다"; stop_run; return; fi
    else
      miss=0
    fi
  done
}
# PC 쪽 연결 감시(LINK_WATCH=1): 1 s마다 ping, LINK_MISS번 잇달아 안 되면 판을 멈춘다(로봇은 시간 제한이 멈춘다)
link_watch() {
  local miss=0
  while sleep 1; do
    if ping -c 1 -W 1 "$RHOST" > /dev/null 2>&1; then miss=0; continue; fi
    miss=$((miss + 1))
    if [ $miss -ge $LINK_MISS ]; then
      say "!!! 멈춤: 로봇 연결이 끊겼다(ping $miss번 잇달아 실패). 지금 바퀴를 손으로 멈춰라(1.5절) !!!"
      stop_run; return
    fi
  done
}
if dry; then
  [ "$CTL" = G ] && echo "[pc] 지켜봄: ros2 topic echo --once /$NS/$G/compute_ms (G가 Nav2 goal을 몰면 온다)"
  echo "[robot] $WATCH_S s마다 vcgencmd get_throttled, launch 로그 over_slow"
  [ "$LINK_WATCH" = 0 ] || echo "[pc] 1 s마다 ping $RHOST(${LINK_MISS}번 잇달아 안 되면 바퀴를 손으로 멈추라고 찍고 판을 멈춘다)"
else
  rm -f "$runs/.fleet_$TAG.pid"
  if [ "$CTL" = G ]; then
    ( timeout 900 ros2 topic echo --once "/$NS/$G/compute_ms" std_msgs/msg/Float32 > "$runs/gwatch_$TAG.txt" 2>&1
      grep -q "data:" "$runs/gwatch_$TAG.txt" && say "G 확인: $G/compute_ms가 왔다(G가 Nav2 goal을 몬다)" ) &
    watch+=($!)
  fi
  health_watch &
  watch+=($!)
  if [ "$LINK_WATCH" = 1 ]; then link_watch & watch+=($!); fi
fi

# ---- 관제: 띄운 20 s 뒤 주문이 들어가 로봇이 움직인다. Ctrl+C로 끝낸다 ----
say "== 관제 시작(작업공간 $WS). 20 s 뒤 주문 R-001. 로봇이 P-1에 서면 Ctrl+C"
if dry; then
  echo "[pc] ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false fake_robots:=none robots:=$NS map_file:=v7 scenario:=$SC monitor:=false dock_wait_robots:=$NS record:=$runs/fleet_$TAG.jsonl result_dir:=$runs/result_$TAG"
else
  # 관제는 SUPER 없이 읽는다(pc_env.sh 머리말). 이 셸의 ros2 명령 환경은 그대로 둔다
  ( SUPER=0 NAV2FLEET_WS_SETUP="$WS/install/setup.bash" source "$REPO/tools/real_pode/pc_env.sh" || exit 1
    echo "$BASHPID" > "$runs/.fleet_$TAG.pid"
    exec ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false \
      fake_robots:=none robots:="$NS" map_file:=v7 scenario:="$SC" monitor:=false \
      dock_wait_robots:="$NS" record:="$runs/fleet_$TAG.jsonl" result_dir:="$runs/result_$TAG" ) 2>&1 | tee -a "$runs/fleet_$TAG.out"
  frc=${PIPESTATUS[0]}
  rm -f "$runs/.fleet_$TAG.pid"
  say "관제가 끝났다(종료 코드 $frc)"
  if [ "$CTL" = G ] && ! grep -q "data:" "$runs/gwatch_$TAG.txt" 2> /dev/null; then
    say "!!! G의 compute_ms를 한 번도 보지 못했다(G가 몰지 않았을 수 있다. bag으로 확인한다) !!!"
    [ "$frc" != 0 ] || frc=4
  fi
fi
exit "$frc"
