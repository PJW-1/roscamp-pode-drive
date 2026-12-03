#!/usr/bin/env bash
# 판 끝(CLEAN_LAPS_END 뒤): 로봇을 내리고 기록을 마무리해 PC로 가져온다:  TAG=1204_fw_off1 down.sh
set -uo pipefail
TAG=${TAG:?TAG가 필요하다}
source "$(dirname "$(readlink -f "$0")")/common.sh"
say "== 내리는 중"
bad=0
off=$(clock_offset) && say "시계 차 robot-pc ${off% *} s (왕복 절반 ${off#* } s)"
rs './stop.sh' 2>&1 | tee -a "$runs/run_$TAG.log"
if [ "${PIPESTATUS[0]}" != 0 ]; then
  say "stop.sh가 실패했다. 한 번 더 내린다"; rs './stop.sh' 2>&1 | tee -a "$runs/run_$TAG.log"
  [ "${PIPESTATUS[0]}" = 0 ] || { bad=1; say "!!! 로봇에 launch 프로세스가 남았을 수 있다. ssh로 확인한다 !!!"; }
fi
# CPU 기록: INT로 마무리, 10 s 안에 안 끝나면 TERM
# pid 파일의 번호가 우리 cpu_log.py일 때만 신호를 보내고, 끝나면 pid 파일을 지운다
rs "[ -s logs/cpu_$TAG.pid ] || exit 0; pid=\$(cat logs/cpu_$TAG.pid)
    tr '\\0' ' ' 2> /dev/null < /proc/\$pid/cmdline | grep -qF -- 'cpu_log.py --out logs/cpu_$TAG.csv --interval ' || { rm -f logs/cpu_$TAG.pid; echo 'cpu 기록: 이미 끝남'; exit 0; }
    kill -INT \$pid 2> /dev/null
    for _ in \$(seq 20); do kill -0 \$pid 2> /dev/null || { rm -f logs/cpu_$TAG.pid; exit 0; }; sleep 0.5; done
    echo 'cpu: INT 뒤에도 살아 있어 TERM'; kill -TERM \$pid; sleep 1
    kill -0 \$pid 2> /dev/null && { echo 'cpu: TERM 뒤에도 살아 있다'; exit 1; }; rm -f logs/cpu_$TAG.pid" 2>&1 | tee -a "$runs/run_$TAG.log"
[ "${PIPESTATUS[0]}" = 0 ] || { bad=1; say "!!! CPU 기록이 끝나지 않았다 !!!"; }
rs './bag_record.sh stop' 2>&1 | tee -a "$runs/run_$TAG.log"
[ "${PIPESTATUS[0]}" = 0 ] || { bad=1; say "!!! 판 bag이 마무리되지 않았다. 복사한 bag은 믿지 않는다 !!!"; }
say "throttle 끝: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"
say "남은 프로세스: $(rs 'pgrep -af "real_pode.launch|component_container|pode_fsm|ros2 bag" | grep -v pgrep | wc -l')"
launch=$(rs 'ls -t logs/launch_*.log | head -1')
setsid -w scp -q -r "$R:nav2fleet_real/bags/$TAG" "$out/" 2>&1 | tee -a "$runs/run_$TAG.log"
[ "${PIPESTATUS[0]}" = 0 ] && [ -f "$out/$TAG/metadata.yaml" ] || { bad=1; say "!!! 판 bag을 다 가져오지 못했다(metadata.yaml 없음) !!!"; }
# 파일마다 따로 가져와 빠진 것을 알린다
for f in "logs/cpu_$TAG.csv" "logs/cpu_$TAG.log" "logs/bag_$TAG.log" "$launch"; do
  setsid -w scp -q "$R:nav2fleet_real/$f" "$out/logs/" 2>&1 | tee -a "$runs/run_$TAG.log"
  [ "${PIPESTATUS[0]}" = 0 ] || { bad=1; say "!!! 가져오지 못함: $f !!!"; }
done
l="$out/logs/$(basename "$launch")"
say "가져온 곳: $out ($(basename "$launch"))"
say "외삽 경고: $(grep -ci 'extrapolat' "$l")줄, 주기 놓침: $(grep -c 'Control loop missed its desired rate' "$l")줄"
[ $bad = 0 ] || say "!!! 빠진 것이 있다. 위 줄을 본다 !!!"
exit $bad
