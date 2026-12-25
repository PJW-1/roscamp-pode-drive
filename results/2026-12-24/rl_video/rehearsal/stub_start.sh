#!/usr/bin/env bash
# 예행용 start.sh: 실물 대신 Gazebo를 띄운다. rehearse.sh가 가짜 홈에 넣는다
cd "$(dirname "$(readlink -f "$0")")" || exit 1
echo "stub start: $* | RL=$RL_POLICY AISLE=$AISLE_FIRST KEEP=$PLAN_KEEP LOC=$LOC_TRUST | $DISCOVERY_SERVER $NET_DOMAIN"; sleep ${STUB_LATE:-0}
mkdir -p logs; exec 9> logs/start.lock; flock -n 9 || { echo "another start.sh is running; try again"; exit 1; }   # 실물 start.sh와 같다
source /opt/ros/jazzy/setup.bash; source "$RLV_BUILD/install/${RLV_ENV:+local_}setup.bash"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT; export ROS_DOMAIN_ID=$NET_DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp GZ_PARTITION=rl_fake; ! grep -qi microsoft /proc/version || export GALLIUM_DRIVER=d3d12
sleep ${STUB_WAIT:-0}
log=logs/launch_$(date +%H%M%S).log; rm -f logs/launch.pid
setsid bash -c 'echo $$ > logs/launch.pid
 (exec -a real_pode.launch.py sleep 100000) &
 exec env --default-signal=INT ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false fsm:=true start:=O_IN nav_overrides:='"$REPO"'/sim/fleet_gz_sim/nav_overrides/follow_path_rl_demohistsym.yaml lidar_noise:=0.003 scan_filter:=false aisle_first:=true plan_keep:=false nav_log_level:=info' > $log 2>&1 < /dev/null 9>&- &
( for i in $(seq 60); do grep -q "Managed nodes are active" $log && break; sleep 1; done; sleep 3
  python3 "$RH/place.py" boxes; python3 "$RH/place.py" back ) > logs/stub_place.log 2>&1 < /dev/null 9>&- &
sleep 2; echo "started $log"
