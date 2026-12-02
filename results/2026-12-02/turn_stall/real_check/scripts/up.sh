#!/usr/bin/env bash
# 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓은 뒤 PC에서:  DOCK=1 TAG=1202_ts_order up.sh
# 판 bag과 CPU 기록을 켜고 기본 controller(RPP)로 띄운다. 주행은 하지 않는다. DOCK=1이면 DOCK_STUB=1로 띄운다
set -uo pipefail
TAG=${TAG:?TAG가 필요하다}
DOCK=${DOCK:-0}
# 시작 자세(x y yaw). 앞 판이 끝난 자리에서 이어 띄울 때 준다
START=${START:-0.12 0.10 1.5708}
source "$(dirname "$(readlink -f "$0")")/common.sh"
[[ $DOCK == 0 || $DOCK == 1 ]] || die "bad DOCK: $DOCK"
[[ $START =~ ^-?[0-9.]+\ -?[0-9.]+\ -?[0-9.]+$ ]] || die "bad START: $START"

# ---- 시작 전 확인 ----
rs true || die "로봇 $R에 ssh가 안 된다"
ss -lun | grep -q ':11811 ' || die "PC 디스커버리 서버(11811)가 없다"
rs '[ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null' && die "로봇에서 launch가 이미 돈다(stop.sh 먼저)"
rs "[ ! -e bags/$TAG ]" || die "로봇에 bags/$TAG가 이미 있다. TAG를 바꾼다"
[ ! -e "$out/$TAG" ] || die "PC에 $out/$TAG가 이미 있다. TAG를 바꾼다"
pcenv || die "pc_env.sh"
say "== $TAG 올림: $NS RPP DOCK=$DOCK 시작 자세 ($START) (키트 $(rs 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT'))"
say "throttle 시작: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"

# ---- 기록 켜기 ----
# 여기부터 실패하면 기록기나 로봇 묶음이 남을 수 있다: 무엇이 남았는지 알리고 down.sh를 가리킨다
die() {
  say "멈춤: $*"
  say "!!! 로봇에 판 bag · CPU 기록 · launch가 남았을 수 있다. TAG=$TAG down.sh로 내린다 !!!"
  exit 1
}
trap 'die "신호로 끊겼다"' INT TERM
rs "rm -f logs/cpu_$TAG.pid" || die "로봇의 옛 pid 파일을 지우지 못했다"
rs "./bag_record.sh start $NS $TAG" 2>&1 | tee -a "$runs/run_$TAG.log"
[ "${PIPESTATUS[0]}" = 0 ] || die "판 bag을 켜지 못했다"
rs "setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_$TAG.csv --interval 1 \
    --match component_container --match pode_fsm > logs/cpu_$TAG.log 2>&1 < /dev/null &
    echo \$! > logs/cpu_$TAG.pid" || die "CPU 기록을 켜지 못했다"
sleep 2; rs "kill -0 \$(cat logs/cpu_$TAG.pid)" || die "CPU 기록이 바로 끝났다(logs/cpu_$TAG.log)"

# ---- 띄우기 (MPPI · RL은 주지 않는다) ----
rs "DOCK_STUB=$DOCK ./start.sh $NS $START" 2>&1 | tee -a "$runs/run_$TAG.log"
[ "${PIPESTATUS[0]}" = 0 ] || die "start.sh 실패"

# ---- Nav2 active 뒤 IDLE까지 ----
say "Nav2가 뜨기를 기다린다(최대 180 s)"
ok=0; st=
end=$((SECONDS + 180))
while [ $SECONDS -lt $end ]; do
  st=$(timeout 8 ros2 topic echo "/$NS/state" --once --qos-reliability best_effort --field state 2> /dev/null | head -1)
  rs 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && die "launch 로그에 실패 줄이 있다"
  [ "$st" = IDLE ] && { ok=1; break; }
  sleep 5
done
[ $ok = 1 ] || die "180 s 안에 IDLE이 되지 않았다. 마지막 상태: ${st:-없음}"
say "배터리: $(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2>&1 | head -1)"
say "== 올림 끝. 주행 전이다"
