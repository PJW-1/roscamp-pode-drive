#!/usr/bin/env bash
# 시뮬 odom 30 Hz 고침 확인: 로봇 한 대를 headless로 띄우고 odom을 25 s 녹화한다(주행 없음)
# 도메인 65는 12-03 이 작업 몫이다. 다시 돌릴 때는 비어 있는 도메인과 새 R을 쓴다
R=/home/ane/ros2camp/podedrive_ws/odom30_2026-12-03
LOCKD=/home/ane/ros2camp/.heavy_run.lock
source /opt/ros/jazzy/setup.bash
source ~/pinky_deps_ws/install/setup.bash
source /home/ane/ros2camp/wt/odom30-ws/install/setup.bash
export ROS_DOMAIN_ID=65 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
set -u
HAVE=0
mine() { for p in /proc/[0-9]*; do { tr '\0' '\n' < "$p/environ"; } 2>/dev/null | grep -qx "ODOM30_RUN=$$" && echo "${p#/proc/}"; done; }
stop() {
  rest=$(mine); [ -n "$rest" ] && { kill -INT $rest 2>/dev/null; sleep 8; }
  rest=$(mine); [ -n "$rest" ] && { kill -9 $rest 2>/dev/null; sleep 1; }
  [ "$HAVE" = 1 ] && rm -rf "$LOCKD"; HAVE=0
}
trap stop EXIT
trap 'exit 130' INT TERM
# 앞 판의 bag(원자료)을 지우지 않는다
[ -e "$R/bag" ] && { echo "$R/bag exists, move it or change R"; exit 6; }
for i in $(seq 360); do
  mkdir "$LOCKD" 2>/dev/null && { HAVE=1; break; }
  [ "$i" = 1 ] && echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"
  sleep 30
done
[ "$HAVE" = 1 ] || { echo "no lock, stop"; exit 3; }
echo "odom30_check $$ $(date -Is)" > "$LOCKD/owner"
if pgrep -f "^gz sim" > /dev/null; then echo "other gz sim is running, stop"; exit 5; fi
echo "start $(date +%T) git $(git -C /home/ane/ros2camp/podedrive_ws/src/roscamp-pode-drive/.claude/worktrees/agent-a59b6879580194019 rev-parse --short HEAD)"
( cd "$R" && ODOM30_RUN=$$ GZ_PARTITION=odom30_$$ ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false fsm:=false start:=O_IN > launch.out 2>&1 ) &
ok=0
for i in $(seq 60); do
  ODOM30_RUN=$$ timeout 8 ros2 topic echo /pode1/odom --once > /dev/null 2>&1 && { ok=1; break; }
  sleep 2
done
[ $ok = 1 ] || { echo "odom did not come up, see launch.out"; exit 4; }
sleep 10
( ODOM30_RUN=$$ timeout -s INT 25 ros2 bag record -s mcap -o "$R/bag" /pode1/odom /clock > "$R/bag.out" 2>&1 )
echo "recorded $(date +%T)"
stop
echo "end $(date +%T)"
