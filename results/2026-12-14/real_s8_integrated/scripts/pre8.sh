#!/usr/bin/env bash
# 8단계 판 전 확인(움직임 없음): 카메라 hz, 로봇 쪽 Dock 서버 비켜남 + PC dock_server 하나, 경로 보고, 온도 · throttled · 배터리(기록만)
set -uo pipefail
source ~/real_1214/step8/env8.sh || exit 1
SUPER=1 source tools/real_pode/net.sh
source ~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh > /dev/null
export ROS_SUPER_CLIENT=TRUE
ROBOTS="pode1 pode2 pode3" bad=0
echo "== $(date +%T) 카메라 hz(기대 약 17)"
for r in $ROBOTS; do
  hz=$(timeout 10 ros2 topic hz /$r/camera/image_raw --window 40 2>&1 | sed -n 's/^average rate: *//p' | tail -1)
  echo "$r camera ${hz:-없음} Hz"
  awk -v h="${hz:-0}" 'BEGIN{exit !(h >= 15 && h <= 19)}' || bad=1
done
echo "== $(date +%T) 경로 보고 · 상태"
for r in $ROBOTS; do
  n=$(timeout 20 ros2 topic info /$r/move_plan 2>&1 | sed -n 's/^Publisher count: *//p')
  echo "$r move_plan publishers ${n:-?} state $(pode_state $r)"
  [ "${n:-0}" -ge 1 ] || bad=1
done
echo "== $(date +%T) 로봇 쪽 Dock 서버(DOCK_STUB=1이면 /podeN/dock_fsm만)"
list=$(timeout 20 ros2 action list 2>/dev/null)
for r in $ROBOTS; do
  echo "$r: $(echo "$list" | grep "^/$r/dock" | tr '\n' ' ')"
  echo "$list" | grep -qx "/$r/dock" && { echo "  멈춤 조건: 관제 전부터 /$r/dock 서버가 있다"; bad=1; }
done
echo "== $(date +%T) PC dock_server 단독(관제와 같은 dock.launch.py · dock.yaml)으로 /podeN/dock 서버 수"
pids=()
for r in $ROBOTS; do
  setsid ros2 launch pode_dock dock.launch.py robot:=$r > $S8/pre_dock_$r.log 2>&1 & pids+=($!)  # 그룹째 내리려고 새 그룹
done
sleep 8
for r in $ROBOTS; do
  n=$(timeout 15 ros2 action info /$r/dock 2>&1 | sed -n 's/^Action servers: *//p')
  echo "$r /$r/dock servers ${n:-?}"
  [ "${n:-0}" = 1 ] || bad=1
done
for p in "${pids[@]}"; do kill -INT -- -$p 2>/dev/null; done
sleep 3
for p in "${pids[@]}"; do kill -0 -- -$p 2>/dev/null && { echo "그룹 $p 남음, TERM"; kill -TERM -- -$p; }; done
sleep 2
wait 2>/dev/null
# 단독 dock_server가 하나라도 남으면 관제와 겹쳐 /podeN/dock 서버가 둘이 된다(12-14 run1에서 그랬다)
left=$(for p in "${pids[@]}"; do pgrep -g $p; done)
[ -z "$left" ] || { echo "멈춤 조건: 단독 dock_server가 남음: $left"; bad=1; }
echo "== $(date +%T) 온도 · throttled · 배터리(기록만)"
for h in $P1 $P2 $P3; do echo "$h: $(ssh $h 'vcgencmd measure_temp; vcgencmd get_throttled' | tr '\n' ' ')"; done
for r in $ROBOTS; do batt_ok $r || true; done   # 50 % 기준은 쓰지 않는다(기록만)
echo "== $(date +%T) 판 전 확인 $([ $bad = 0 ] && echo 통과 || echo '미달(멈춤)')"
exit $bad
