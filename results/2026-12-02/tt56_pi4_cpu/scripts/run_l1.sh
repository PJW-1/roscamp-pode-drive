#!/usr/bin/env bash
# 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓은 뒤 PC에서:  run_l1.sh
# 기록(판 bag, CPU, 계산 시간 bag)을 켜고 MPPI L1로 띄운 뒤 Nav2 goal을 왕복하고,
# 모두 멈춘 다음 기록을 PC(robot/)로 가져와 판정한다. 디스커버리 서버가 PC에서 먼저 돌아야 한다.
# 다르게: TAG=.. LAPS=.. MPPI=0(RPP, 계산 시간 bag 없음) DRY=1(주행 없음) run_l1.sh.  Ctrl+C면 로봇을 내리고 기록을 마무리한다
# STILL_S=60이면 IDLE 뒤 주행 전에 그만큼 서 있는다(정지 CPU 창). PIDSTAT=1이면 로봇에서 pidstat -u 1을 함께 남긴다.
# 출발 자세: START_X START_Y START_YAW(기본 P-1 북쪽 0.12 0.10 1.5708). 앞 판이 E-3에서 끝났으면 0.64 0.24 -0.690
set -uo pipefail
R=${ROBOT_HOST:-pinky@192.168.0.201}
NS=${NS:-pode2}
TAG=${TAG:-1202_l1}
LAPS=${LAPS:-3}
MPPI=${MPPI:-1}
DRY=${DRY:-0}  # 1이면 띄우고 확인만 하고 주행 없이 내린다
STILL_S=${STILL_S:-0}
# DRIVER=fsm이면 Nav2 goal 대신 pode_fsm move_to(nav_goal)로 달린다(관제 heartbeat 흉내, fsm_laps.py)
DRIVER=${DRIVER:-laps}
FSM_OVERLAY=${FSM_OVERLAY:-/tmp/claude-1000/-home-ane-ros2camp/6ebd5370-5803-493a-9e01-7863b4fee309/scratchpad/tt56_install/local_setup.bash}
PIDSTAT=${PIDSTAT:-0}
export START_X=${START_X:-0.12} START_Y=${START_Y:-0.10}
START_YAW=${START_YAW:-1.5708}
REPO=$HOME/ros2camp/podedrive_ws/src/roscamp-pode-drive
here=$(dirname "$(readlink -f "$0")")
out="$here/robot"
log="$here/run_$TAG.log"
mkdir -p "$out"

say() { echo "$(date +%T) $*" | tee -a "$log"; }
die() { say "멈춤: $*"; exit 1; }
# 원격 명령. "a && b &"는 목록 전체가 뒤로 가 ssh 출력을 쥐므로, 뒤로 보낼 명령은 리다이렉트와 함께 한 줄에 둔다
rs() { ssh -o BatchMode=yes -o ConnectTimeout=5 "$R" "cd ~/nav2fleet_real || exit 1; $1"; }

# ---- 시작 전 확인 ----
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || die "bad TAG: $TAG"
[[ $LAPS =~ ^[1-9][0-9]*$ ]] || die "bad LAPS: $LAPS"
[[ $MPPI == 0 || $MPPI == 1 ]] || die "bad MPPI: $MPPI"
[[ $STILL_S =~ ^[0-9]+$ ]] || die "bad STILL_S: $STILL_S"
[[ $DRIVER == laps || $DRIVER == fsm ]] || die "bad DRIVER: $DRIVER"
[ "$DRIVER" = laps ] || [ -f "$FSM_OVERLAY" ] || die "FSM_OVERLAY가 없다: $FSM_OVERLAY"
[[ $PIDSTAT == 0 || $PIDSTAT == 1 ]] || die "bad PIDSTAT: $PIDSTAT"
for v in "$START_X" "$START_Y" "$START_YAW"; do
  [[ $v =~ ^-?[0-9]+(\.[0-9]+)?$ ]] || die "bad start pose: $START_X $START_Y $START_YAW"
done
rs true || die "로봇 $R에 ssh가 안 된다"
ss -lun | grep -q ':11811 ' || die "PC 디스커버리 서버(11811)가 없다. tools/real_pode/discovery_server.sh 먼저"
rs '[ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null' && die "로봇에서 launch가 이미 돈다(stop.sh 먼저)"
rs "[ ! -e bags/$TAG ] && [ ! -e bags/${TAG}_mppi ]" || die "로봇에 bags/$TAG가 이미 있다. TAG를 바꾼다"
[ ! -e "$out/$TAG" ] && [ ! -e "$out/${TAG}_mppi" ] || die "PC에 $out/$TAG가 이미 있다. TAG를 바꾼다"
SUPER=1 source "$REPO/tools/real_pode/pc_env.sh" || die "pc_env.sh"

say "== $TAG 시작: $NS MPPI=$MPPI LAPS=$LAPS STILL_S=$STILL_S DRIVER=$DRIVER 출발 ($START_X, $START_Y, $START_YAW) ($(rs 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT'))"
say "throttle 시작: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"

# ---- 끝낼 때 (Ctrl+C, 실패 포함) ----
started=0
cleanup() {
  trap - EXIT
  # 빈 trap은 자식(ssh, tee, scp)에도 무시가 물려 정리가 끝까지 간다
  trap '' INT TERM
  echo "정리 중에는 Ctrl+C가 듣지 않는다"
  [ $started = 1 ] || return
  say "== 내리는 중"
  rs './stop.sh' 2>&1 | tee -a "$log"
  if [ "${PIPESTATUS[0]}" != 0 ]; then
    say "stop.sh가 실패했다. 한 번 더 내린다"; rs './stop.sh' 2>&1 | tee -a "$log"
    [ "${PIPESTATUS[0]}" = 0 ] || say "!!! 로봇에 launch 프로세스가 남았을 수 있다. 로봇을 들고 ssh로 확인한다 !!!"
  fi
  # 계산 시간 bag과 CPU 기록: INT로 마무리, 10 s 안에 안 끝나면 TERM
  for p in "bag_${TAG}_mppi" "cpu_$TAG" "pidstat_$TAG"; do
    rs "[ -s logs/$p.pid ] || exit 0; pid=\$(cat logs/$p.pid); kill -INT \$pid 2> /dev/null
        for _ in \$(seq 20); do kill -0 \$pid 2> /dev/null || exit 0; sleep 0.5; done
        echo '$p: INT 뒤에도 살아 있어 TERM'; kill -TERM \$pid
        for _ in \$(seq 10); do kill -0 \$pid 2> /dev/null || exit 0; sleep 0.5; done
        echo '$p: TERM 뒤에도 살아 있다(pid '\$pid')'" 2>&1 | tee -a "$log"
  done
  rs './bag_record.sh stop' 2>&1 | tee -a "$log"
  say "throttle 끝: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"
  # 기록 가져오기
  local launch
  launch=$(rs 'ls -t logs/launch_*.log | head -1')
  setsid -w scp -q -r "$R:nav2fleet_real/bags/$TAG" "$out/" 2>&1 | tee -a "$log"
  [ $MPPI = 1 ] && setsid -w scp -q -r "$R:nav2fleet_real/bags/${TAG}_mppi" "$out/" 2>&1 | tee -a "$log"
  [ "$PIDSTAT" = 1 ] && setsid -w scp -q "$R:nav2fleet_real/logs/pidstat_$TAG.txt" "$out/" 2>&1 | tee -a "$log"
  setsid -w scp -q "$R:nav2fleet_real/logs/cpu_$TAG.*" "$R:nav2fleet_real/logs/bag_$TAG*.log" \
    "$R:nav2fleet_real/$launch" "$out/" 2>&1 | tee -a "$log"
  say "가져온 곳: $out ($(basename "$launch"))"
  if [ $MPPI = 1 ] && [ -f "$out/${TAG}_mppi/metadata.yaml" ]; then
    say "== 판정 (p95 25 ms 이하, 50 ms 초과 0번)"
    python3 "$REPO/tools/mppi_timing/timing_report.py" --bag "$out/${TAG}_mppi" \
      --controller FollowPathMPPI --max-p95 25 --max-over-slow 0 2>&1 | tee -a "$log"
    say "판정 종료 코드 ${PIPESTATUS[0]} (0 통과, 1 미달, 2 자료 없음)"
  elif [ $MPPI = 1 ]; then
    say "계산 시간 bag의 metadata.yaml이 없다. 판정하지 못했다"
  fi
}
trap cleanup EXIT
trap 'say "Ctrl+C"; exit 130' INT TERM

# ---- 기록 켜기 ----
rs "rm -f logs/cpu_$TAG.pid logs/bag_${TAG}_mppi.pid logs/pidstat_$TAG.pid" || die "로봇의 옛 pid 파일을 지우지 못했다"
started=1
rs "./bag_record.sh start $NS $TAG" 2>&1 | tee -a "$log"
[ "${PIPESTATUS[0]}" = 0 ] || die "판 bag을 켜지 못했다"
rs "setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_$TAG.csv --interval 1 \
    --match component_container --match pode_fsm > logs/cpu_$TAG.log 2>&1 < /dev/null &
    echo \$! > logs/cpu_$TAG.pid" || die "CPU 기록을 켜지 못했다"
sleep 2; rs "kill -0 \$(cat logs/cpu_$TAG.pid)" || die "CPU 기록이 바로 끝났다(logs/cpu_$TAG.log)"
if [ "$PIDSTAT" = 1 ]; then
  rs "setsid env --default-signal=INT pidstat -u -h 1 > logs/pidstat_$TAG.txt 2>&1 < /dev/null &
      echo \$! > logs/pidstat_$TAG.pid" || die "pidstat을 켜지 못했다"
  sleep 2; rs "kill -0 \$(cat logs/pidstat_$TAG.pid)" || die "pidstat이 바로 끝났다"
fi

# ---- 띄우기 ----
rs "MPPI=$MPPI ./start.sh $NS $START_X $START_Y $START_YAW" 2>&1 | tee -a "$log"
[ "${PIPESTATUS[0]}" = 0 ] || die "start.sh 실패"
if [ $MPPI = 1 ]; then
  # 토픽이 생기기 전에 켜도 생기면 구독한다. 첫 계산부터 담는다
  rs "SUPER=1 source env.sh > /dev/null || exit 1; setsid env --default-signal=INT ros2 bag record -s mcap \
      -o bags/${TAG}_mppi /$NS/FollowPathMPPI/compute_ms > logs/bag_${TAG}_mppi.log 2>&1 < /dev/null &
      echo \$! > logs/bag_${TAG}_mppi.pid" || die "계산 시간 bag을 켜지 못했다"
  sleep 2; rs "kill -0 \$(cat logs/bag_${TAG}_mppi.pid)" || die "계산 시간 bag이 바로 끝났다"
fi

# ---- 준비될 때까지: Nav2 active 뒤 IDLE, MPPI면 선택 줄과 구독 ----
say "Nav2가 뜨기를 기다린다(최대 180 s)"
ok=0
end=$((SECONDS + 180))
while [ $SECONDS -lt $end ]; do
  st=$(timeout 8 ros2 topic echo "/$NS/state" --once --qos-reliability best_effort --field state 2> /dev/null | head -1)
  rs 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && die "launch 로그에 실패 줄이 있다"
  if [ "$st" = IDLE ]; then
    if [ $MPPI = 0 ] || rs "grep -q 'Subscribed to topic' logs/bag_${TAG}_mppi.log"; then ok=1; break; fi
  fi
  sleep 5
done
[ $ok = 1 ] || die "180 s 안에 IDLE(또는 계산 시간 bag 구독)이 되지 않았다. 마지막 상태: ${st:-없음}"
if [ $MPPI = 1 ]; then
  rs 'grep -q "MPPI measure on" "$(ls -t logs/launch_*.log | head -1)"' || die "launch 로그에 MPPI measure on 줄이 없다"
  tree=$(timeout 15 ros2 param get "/$NS/bt_navigator" default_nav_to_pose_bt_xml 2>&1)
  say "트리: $tree"
  grep -q nav2_tree_mppi <<<"$tree" || die "bt_navigator가 MPPI 트리를 쓰지 않는다"
fi
say "배터리: $(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2>&1 | head -1)"

# ---- 주행 ----
if [ "$DRY" = 1 ]; then say "DRY: 주행 없이 내린다"; sleep 12; exit 0; fi
if [ "$STILL_S" -gt 0 ]; then
  say "정지 시작 ($STILL_S s)"; sleep "$STILL_S"; say "정지 끝"
fi
say "== 주행 $LAPS바퀴"
if [ "$DRIVER" = fsm ]; then
  # MoveTo 정의가 로봇과 같은 빌드(main 인터페이스)를 겹쳐 쓴다
  bash -c 'source "$1" && exec python3 "$2" "$3" "$4" "$5"' _ "$FSM_OVERLAY" "$here/fsm_laps.py" "$NS" "$TAG" "$LAPS"
else
  "$here/laps.sh" "$NS" "$TAG" "$LAPS"
fi
lrc=$?
say "laps 종료 코드 $lrc (0이면 $LAPS바퀴 모두 SUCCEEDED)"
sleep 12  # TimingShim 요약 창 하나가 더 지나게
exit $lrc
