#!/bin/bash
# 2단계 재판정 Gazebo 1판. 사용: run_gz.sh <판 이름>  (gz.lock 안에서 부른다)
RUN=/home/ane/gz_runs/a1207pm/s2remerge/$1
mkdir -p "$RUN"
WS=/home/ane/ros2camp/academy_1207_pm/ws_s2remerge
source /opt/ros/jazzy/setup.bash
source /home/ane/ros2camp/academy_1207_pm/simenv.sh 71
source "$WS/install/setup.bash"
{
  date
  /home/ane/ros2camp/academy_1207_pm/precheck.sh 71; echo "precheck rc=$?"
  nvidia-smi --query-gpu=name,driver_version --format=csv
  env | grep -E "GALLIUM|LIBGL|MESA|__GLX|__NV|DISPLAY|GZ_PARTITION|ROS_DOMAIN|ROS_AUTOMATIC|ROS_LOCALHOST" | sort
  free -m
} > "$RUN/env.txt" 2>&1
grep -q "precheck rc=0" "$RUN/env.txt" || { echo "precheck 실패"; exit 1; }
avail=$(free -m | awk '/^Mem:/{print $7}')
[ "$avail" -lt 3000 ] && { echo "메모리 부족 $avail"; exit 4; }
date +%s > "$RUN/start"
timeout 1500 ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true \
  gui:=false rviz:=none result_dir:="$RUN" > "$RUN/launch.log" 2>&1
echo "launch rc=$?" > "$RUN/rc"
date +%s >> "$RUN/start"
