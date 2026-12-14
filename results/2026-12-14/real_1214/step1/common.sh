# 1단계 공용: env_rb.sh + nav_1214b.md 0.2절 legs_init · g + bat
source /home/ane/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh
export NAV2FLEET_WS_SETUP=$HOME/ros2camp/wt/c-1214/install/setup.bash
SUPER=1 source $HOME/ros2camp/wt/c-1214/tools/real_pode/pc_env.sh
A3D=$WT/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real
SRC=$HOME/ros2camp/wt/c-1214; SHA=8e95427a
S1=$HOME/real_1214/step1
legs_init() {
  LEGS=$A3D/runs/legs_$1.csv; GT=$1; GI=0
  [ -e "$LEGS" ] && { echo "$LEGS가 이미 있다. TAG를 바꾼다"; LEGS=; return 1; }
  echo "tag,idx,cell,planner,ctl,kind,from,to,cli_s,status,compute_ms" > "$LEGS"; }
g() {
  local t0 t1 res st
  t0=$(date +%s.%N)
  res=$(timeout --foreground -s INT -k 10 120 ros2 action send_goal /pode2/navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $1, y: $2}, orientation: {z: $3, w: $4}}}}" 2>&1)
  t1=$(date +%s.%N)
  st=$(sed -n 's/.*Goal finished with status: \([A-Z_]*\).*/\1/p' <<< "$res" | tail -1); st=${st:-NO_RESULT}
  if [ -n "${LEGS:-}" ]; then echo "$GT,$GI,$CELL,$PLN,$CTL,$5,$6,$7,$(printf '%.1f' "$(echo "$t1 - $t0" | bc)"),$st,hand" >> "$LEGS" \
    || { echo "!!! legs 줄을 쓰지 못했다: 다음 goal을 보내지 않는다"; return 1; }; fi
  GI=$((GI + 1)); echo "$(date +%T) $6 -> $7: $st ($(printf '%.1f' "$(echo "$t1 - $t0" | bc)") s)"; [ "$st" = SUCCEEDED ]; }
gp() { local c0=$CELL; CELL=place; g "$@"; local r=$?; CELL=$c0; return $r; }   # 자리 잡기 · 돌아가기(판정 밖 칸 이름)
bat() { ssh $P2 'cd ~/pinky_pro/build/pinky_bringup/build/lib && python3 -c "from pinky_bringup.pinky_battery import Battery; b = Battery(); print(f\"{b.battery_percentage():.1f} % {b.get_voltage():.3f} V\"); b.close()"'; }
