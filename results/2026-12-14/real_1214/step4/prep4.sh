#!/usr/bin/env bash
# 4단계 준비: 시나리오 · params(6.1절) → bag → 청소 로봇 띄우기 → IDLE · 비용 지도 확인(6.2절). 실패하면 내리고 멈춘다
set -uo pipefail
source ~/real_1214/step4/env4.sh
SUPER=1 source $K/pc_env.sh || exit 1
source ~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh > /dev/null || exit 1
rm -f ~/real_1214/step4/ready_$TAG
down() {
  echo "== $(date +%T) 내림: $1"
  ssh $CL_H 'cd ~/nav2fleet_real && ./stop.sh; ./bag_record.sh stop'; echo "내림 rc $?"
  pode_ps $CL_H | tail -1; exit 1
}
cat > $OUT/cleaner_solo_pode2.yaml <<'YAML'
# 12-14 4단계: 청소 로봇 pode2 혼자(P-1), 주문 없음. 로봇만 실물이고 central과 팔은 가짜다. 벽시계로 돈다
map: v7
seed: 65
speed_factor: 1.0
timeout_s: 1800
stock:
  arm_left: {mentos: 10, choco_bar: 10, mygummy: 10, choco_ball: 10, bungeo_cake: 10}
  arm_right: {mentos: 10, choco_bar: 10, mygummy: 10, choco_ball: 10, bungeo_cake: 10}
orders: []
robots:
  pode2: {start: P-1, speed_scale: 1.0, pose_noise_m: 0.03}
arm: {seconds_per_item: 4.0, swap_seconds: 8.0, fail_rate: 0.0}
dock: {duration_s: 3.0, error_cm: 1.0}
faults: []
expect: {all_orders_finished: true, orders_shipped: 0, orders_partial: 0, orders_held: 0}
YAML
[ $? = 0 ] && [ -s $OUT/cleaner_solo_pode2.yaml ] || { echo "멈춤: 시나리오를 못 씀"; exit 1; }
SRC=$REL/pc/fleet_core/fleet_core/data/fleet_params.yaml
P=$OUT/fleet_params_$TAG.yaml
[ -e "$P" ] && { echo "멈춤: $P가 이미 있다. TAG를 바꾼다"; exit 1; }
sed -E -e "s/^clean_max_laps: [0-9]+( |\$)/clean_max_laps: 1\1/" \
       -e "s/^clean_edge_every: [0-9]+( |\$)/clean_edge_every: 0\1/" \
       -e "s/^clean_edge_corner_radius_m: [0-9.]+( |\$)/clean_edge_corner_radius_m: 0\1/" \
       -e "s/^clean_avoid: [a-z]+( |\$)/clean_avoid: true\1/" "$SRC" > "$P" || { rm -f "$P"; echo "멈춤: params를 못 만듦"; exit 1; }
python3 - "$SRC" "$P" <<'PY' || { rm -f "$P"; echo "멈춤: params 확인 실패"; exit 1; }
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
src, out = sys.argv[1], sys.argv[2]
base, mine = asdict(load_params(src)), asdict(load_params(out))
want = {"clean_max_laps": 1, "clean_edge_every": 0, "clean_edge_corner_radius_m": 0.0, "clean_avoid": True}
diff = {k: mine[k] for k in base if base[k] != mine[k]}
print("params", out, "| 판 값", {k: mine[k] for k in want}, "| SRC에서 바뀐 키", sorted(diff), "| 띠", mine["clean_avoid_detour_half_m"])
assert all(mine[k] == v for k, v in want.items())
assert set(diff) <= set(want)
assert mine["clean_avoid_detour_half_m"] == 0.0
PY
echo "== $(date +%T) 판 앞: $(ssh $CL_H 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp' | tr '\n' ' ')"
B=$(ssh $CL_H 'cd ~/pinky_pro/build/pinky_bringup/build/lib && python3 -c "from pinky_bringup.pinky_battery import Battery; b = Battery(); print(f\"{b.battery_percentage():.1f}\"); b.close()"')
echo "배터리 $B %"; python3 -c "import sys; sys.exit(0 if float('$B') >= 50 else 1)" 2>/dev/null || { echo "멈춤: 배터리 50 % 미만이거나 못 읽음"; exit 1; }
for h in $P1 $P2 $P3; do pode_ps $h > /dev/null || { echo "멈춤: $h에 스택이나 ROS 프로세스가 남았다"; exit 1; }; done
echo "== $(date +%T) bag"
ssh $CL_H "cd ~/nav2fleet_real && BAG_COSTMAP=1 ./bag_record.sh start $CL $TAG" || down "bag 시작 실패"
echo "== $(date +%T) 청소 로봇 띄우기"
ssh $CL_H "cd ~/nav2fleet_real && PLAN_KEEP=0 DOCK_STUB=1 ./start.sh $CL 0.12 0.10 1.5708" || down "start.sh 실패"
end=$(( $(date +%s) + 90 )); s=
while [ $(date +%s) -lt $end ]; do s=$(timeout 12 bash -c "source ~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh >/dev/null; pode_state $CL"); [ "$s" = IDLE ] && break; sleep 2; done
echo "state: $s"; [ "$s" = IDLE ] || down "90 s 안에 IDLE이 안 됨"
timeout -k 2 15 ros2 topic echo /$CL/global_costmap/costmap --once --field info 2>/dev/null | grep -E '^(resolution|width|height):' | tee /dev/stderr | wc -l | grep -qx 3 || down "전역 비용 지도를 못 받음(clean_avoid가 피하지 못함)"
# IDLE은 시작 자리 판정(loc_trust, P-1 슬롯 score)을 지난 뒤에만 된다
ssh $CL_H "grep -h 'start pose trusted' \$(ls -t ~/nav2fleet_real/logs/launch_*.log | head -1) | tail -1"
date +%s > ~/real_1214/step4/ready_$TAG
echo "== $(date +%T) 준비 끝: 관제를 띄운다(관제 Ctrl+C 뒤에는 0.4절 2번으로 손으로 내린다)"
