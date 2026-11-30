#!/usr/bin/env bash
# 녹화 묶음별 녹화기 CPU: 11-26 bag을 재생하며 묶음 셋(지금 그대로, particle_cloud 뺌, scan 뺌)을
# 동시에 녹화하고, 녹화기마다 /proc CPU를 잰다. 실물 bag_record.sh와 같은 형식(mcap, 압축 없음).
# 사용: BAG=<bag> OUT_DIR=<폴더> ROS_DOMAIN_ID=<도메인> bag_cost.sh <바퀴 수> [측정초]
set -u
N=$1; SECS=${2:-60}
: "${BAG:?}" "${OUT_DIR:?}" "${ROS_DOMAIN_ID:?}"
case $ROS_DOMAIN_ID in 6|57|61|71|72) echo "domain $ROS_DOMAIN_ID is taken" >&2; exit 1;; esac
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set +u; source /opt/ros/jazzy/setup.bash; set -u
mkdir -p "$OUT_DIR"
LOG="$OUT_DIR/bag_cost.txt"
ALL="scan|odom|cmd_vel|amcl_pose|particle_cloud|plan|plan_kept|tf|tf_static|state"
declare -A BUNDLE=(
  [now]="$ALL"
  [no_particle]="scan|odom|cmd_vel|amcl_pose|plan|plan_kept|tf|tf_static|state"
  [no_scan]="odom|cmd_vel|amcl_pose|particle_cloud|plan|plan_kept|tf|tf_static|state")
ticks() { awk '{print $14+$15}' "/proc/$1/stat"; }
HZ=$(getconf CLK_TCK)
for r in $(seq 1 "$N"); do
  echo "== r$r $(date +%T) load $(cut -d' ' -f1-3 /proc/loadavg) gz $(pgrep -f 'gz sim' | wc -l)" \
    | tee -a "$LOG"
  ros2 bag play "$BAG" --start-offset "${START_S:-820}" --loop > "$OUT_DIR/play_r$r.log" 2>&1 &
  PLAY=$!
  declare -A PID=()
  for b in now no_particle no_scan; do
    rm -rf "$OUT_DIR/rec_r${r}_$b"
    ros2 bag record -o "$OUT_DIR/rec_r${r}_$b" -s mcap -e "^/pode2/(${BUNDLE[$b]})$" \
      > "$OUT_DIR/rec_r${r}_$b.log" 2>&1 &
    PID[$b]=$!
  done
  sleep 10
  declare -A A=()
  for b in "${!PID[@]}"; do A[$b]=$(ticks "${PID[$b]}"); done
  t0=$(date +%s.%N)
  sleep "$SECS"
  t1=$(date +%s.%N)
  for b in now no_particle no_scan; do
    c=$(ticks "${PID[$b]}")
    python3 -c "import sys; a,c,t0,t1,hz=map(float,sys.argv[1:]); print(f'r$r $b: recorder CPU {(c-a)/hz/(t1-t0)*100:.1f} % over {t1-t0:.0f} s')" \
      "${A[$b]}" "$c" "$t0" "$t1" "$HZ" | tee -a "$LOG"
  done
  for b in "${!PID[@]}"; do kill -INT "${PID[$b]}"; done
  kill -INT $PLAY
  sleep 3
  for p in "${PID[@]}" $PLAY; do kill -0 "$p" 2>/dev/null && kill -TERM "$p"; done
  wait 2>/dev/null
  for b in now no_particle no_scan; do
    ros2 bag info "$OUT_DIR/rec_r${r}_$b" 2>/dev/null | grep -E "^Messages|^Bag size" \
      | tr -s ' ' | paste -sd' ' | sed "s/^/r$r $b: /" | tee -a "$LOG"
    rm -f "$OUT_DIR/rec_r${r}_$b"/*.mcap
  done
done
