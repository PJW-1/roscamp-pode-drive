#!/usr/bin/env bash
# 보기 판(판정 안 함, 12-14 06시 사용자 "보여줘봐"): 통합 빌드 + predict 사본(integ_1214a/r0), 동적 keepout, 장애물 없음. Gazebo 창과 fleet rviz.

HERE=/mnt/c/Users/pjw/ros2camp/wt/final-h4/results/2026-12-13/final_h4
export CA_INSTALL=$HOME/gg_build/r1214/integ/src/install CA_WHEEL=real W6_ENV=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/integ_env.sh
. "$HERE/ca_lib.sh"
R=$HOME/gz_runs/r1214/integ_1214a
OUT=$HOME/gz_runs/r1214/integ_watch_$(date +%m%d_%H%M)
mkdir -p "$OUT"
exec 7> "$HOME/ros2camp/.heavy_run.lock"
echo "waiting for the heavy lock $(date +%T)"; flock 7; echo "lock taken $(date +%T)"
ros_env 89 "fh4_watch_$$" > /dev/null || { echo "ros env failed"; exit 1; }
source $CA_INSTALL/local_setup.bash
echo "fleet_core $(python3 -c "import fleet_core; print(fleet_core.__file__)")"
cp "$R/r0/fleet_params_integ.yaml" "$OUT/h4_fleet_params.yaml" || exit 1
WHEEL=$(wheel_arg) || exit 1
echo "out $OUT partition $GZ_PARTITION wheel $WHEEL start $(date -Is)"
setsid ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 \
  gui:=true rviz:=fleet fleet_record:=true cleaner_follow_wall:=false cleaner_plan_keep:=false \
  goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g "fleet_params_file:=$OUT/h4_fleet_params.yaml" "result_dir:=$OUT" \
  $WHEEL keepout_from_fleet:=true > "$OUT/launch.log" 2>&1 7>&- &
lpid=$!
mpid=  # 카트 없음
setsid ros2 bag record -o "$OUT/bag" -s mcap /central/events /pode1/state /pode2/state /pode3/state \
  /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth /pode1/amcl_pose /pode2/amcl_pose /pode3/amcl_pose \
  /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel /pode1/plan /pode2/plan /pode1/tf /pode2/tf /pode3/tf > "$OUT/bag.log" 2>&1 7>&- &
bpid=$!
echo "launch $lpid bag $bpid" | tee "$OUT/pids.txt"
stop_group() { kill -INT -"$1" 2>/dev/null; for _ in $(seq 20); do kill -0 "$1" 2>/dev/null || return; sleep 1; done
               kill -TERM -"$1" 2>/dev/null; sleep 5; kill -KILL -"$1" 2>/dev/null; }
trap 'echo "signal: stopping"; rm -f "$HOME/ros2camp/.integ_pause"; kill -INT $mpid 2>/dev/null; sleep 3; stop_group $lpid; stop_group $bpid; exit 130' INT TERM HUP
t0=$(date +%s); sum_at=
while kill -0 "$lpid" 2>/dev/null; do
  now=$(date +%s); avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  echo "$(( now - t0 )) $avail" >> "$OUT/mem.txt"
  [ "$avail" -lt 2000 ] && { echo "MEMSTOP MemAvailable $avail MB at $(( now - t0 )) s"; break; }
  [ $(( now - t0 )) -ge 1500 ] && { echo "stop at the 1500 s limit"; break; }
  if [ -e "$OUT/summary.json" ]; then
    [ -n "$sum_at" ] || { sum_at=$now; echo "summary.json at $(( now - t0 )) s"; }
    [ $(( now - sum_at )) -ge 60 ] && { echo "stop 60 s after summary.json"; break; }
  fi
  sleep 2
done
kill -INT "$mpid" 2>/dev/null; sleep 3; stop_group "$lpid"; stop_group "$bpid"
rm -f "$HOME/ros2camp/.integ_pause"  # 쉬던 묶음을 다시 돌린다
echo "end $(date -Is)"
