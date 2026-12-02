#!/usr/bin/env bash
# 로봇을 내리고 기록을 마무리해 PC로 가져온다:  TAG=1202_rl_a down.sh
set -uo pipefail
TAG=${TAG:?TAG가 필요하다}
source "$(dirname "$(readlink -f "$0")")/common.sh"
say "== 내리는 중"
rs './stop.sh' 2>&1 | tee -a "$runs/run_$TAG.log"
if [ "${PIPESTATUS[0]}" != 0 ]; then
  say "stop.sh가 실패했다. 한 번 더 내린다"; rs './stop.sh' 2>&1 | tee -a "$runs/run_$TAG.log"
  [ "${PIPESTATUS[0]}" = 0 ] || say "!!! 로봇에 launch 프로세스가 남았을 수 있다. ssh로 확인한다 !!!"
fi
# CPU 기록: INT로 마무리, 10 s 안에 안 끝나면 TERM
rs "[ -s logs/cpu_$TAG.pid ] || exit 0; pid=\$(cat logs/cpu_$TAG.pid); kill -INT \$pid 2> /dev/null
    for _ in \$(seq 20); do kill -0 \$pid 2> /dev/null || exit 0; sleep 0.5; done
    echo 'cpu: INT 뒤에도 살아 있어 TERM'; kill -TERM \$pid" 2>&1 | tee -a "$runs/run_$TAG.log"
rs './bag_record.sh stop' 2>&1 | tee -a "$runs/run_$TAG.log"
say "throttle 끝: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"
say "남은 프로세스: $(rs 'pgrep -af "real_pode.launch|component_container|pode_fsm|ros2 bag" | grep -v pgrep | wc -l')"
launch=$(rs 'ls -t logs/launch_*.log | head -1')
setsid -w scp -q -r "$R:nav2fleet_real/bags/$TAG" "$out/" 2>&1 | tee -a "$runs/run_$TAG.log"
setsid -w scp -q "$R:nav2fleet_real/logs/cpu_$TAG.*" "$R:nav2fleet_real/logs/bag_$TAG*.log" \
  "$R:nav2fleet_real/$launch" "$out/logs/" 2>&1 | tee -a "$runs/run_$TAG.log"
say "가져온 곳: $out ($(basename "$launch"))"
say "주기 놓침 경고: $(grep -c 'Control loop missed its desired rate' "$out/logs/$(basename "$launch")")번"
