#!/usr/bin/env bash
# 관제까지 붙인 복구 한 판(W4): recover_fleet.sh <이름> <도메인> <CPU 묶음>. 이 PC 안에서만 돈다
cd "$(dirname "$(readlink -f "$0")")"; H=$PWD; : "${LIBS:?}" "${OUT:?}" "${WS:?}" "${FSM_SRC:?}"
source /opt/ros/jazzy/setup.bash; source /home/ane/ros2camp/build_it1218/install/setup.bash; source $WS/install/setup.bash
unset ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; ulimit -c 0
export FSM_TEST=$FSM_SRC/pode/pode_fsm/test ROS_DOMAIN_ID=$2 PYTHONUNBUFFERED=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; port=$((11800+$2)); o=$OUT/$1; rm -rf "$o"; mkdir -p "$o"; P=()
taskset -cp "$3" $$ > /dev/null; export ROS_DISCOVERY_SERVER=127.0.0.1:$port; base=$LD_LIBRARY_PATH; export LD_LIBRARY_PATH=$LIBS/lib6_fix:$base HANG_DIR=$o/hang
/opt/ros/jazzy/bin/fast-discovery-server -i 0 -l 127.0.0.1 -p $port > $o/server.log 2>&1 & P+=($!); sleep 1
START="0.12 0.103" SPEED=0.25 python3 watch_nav.py > $o/nav.log 2>&1 & NAV=$!; P+=($NAV)
sed "s/@S@/0/;s/@N@/50000000/" ann.xml.in > $o/ann.xml
setsid env LD_LIBRARY_PATH=$LIBS/lib6_orig:$base LD_PRELOAD=$LIBS/../evslow_only.so EV_US=3000 EV_ONE_IN=10 EV_ONLY=pode_fsm_node FASTRTPS_DEFAULT_PROFILES_FILE=$o/ann.xml \
  ros2 launch $H/watched.launch.py > $o/launch.log 2>&1 & L=$!; P+=($L); sleep 8
setsid ros2 launch iponic_bringup pc.launch.py use_fake:=true fake_robots:=none use_sim_clock:=false robots:=pode1 dock_wait_robots:=pode1 estop_stub:=true \
  scenario:=$H/orders_pode1.yaml map_file:=v7 params_file:=$H/fleet_params_w4.yaml result_dir:=$o/result record:=$o/fleet.jsonl > $o/fleet.log 2>&1 & F=$!; P+=($F); sleep 12
W=$(pgrep -g $L -f lib/pode_fsm/pode_fsm_watch | head -1); echo "$NAV $F $W" > $o/pids.txt; pgrep -g $L -f lib/pode_fsm/pode_fsm_node | head -1 >> $o/pids.txt
# 첫 주문을 수행하는 도중에 토픽 없애기를 시작하고, 복구를 시작하면 멈춘다
sleep 10; python3 churn_client.py 7 /pode1/pode_fsm > $o/churn.log 2>&1 & CH=$!; P+=($CH); end=$((SECONDS+400))
while [ $SECONDS -lt $end ] && kill -0 $F 2>/dev/null; do sleep 1; [ -n "$CH" ] && grep -q "restarting pode_fsm" $o/launch.log && { kill $CH; CH=; }; done
for p in $NAV $W; do kill -0 $p 2>/dev/null && echo "$p 살아 있음"; done > $o/alive.txt; pgrep -g $L -f lib/pode_fsm/pode_fsm_node | head -1 > $o/fsm_after.txt
for g in $F $L; do kill -INT -- -$g 2>/dev/null; done; sleep 4; for g in $F $L; do kill -TERM -- -$g 2>/dev/null; done; sleep 1; for g in $F $L; do kill -KILL -- -$g 2>/dev/null; done
kill "${P[@]}" 2>/dev/null; sleep 1; kill -9 "${P[@]}" 2>/dev/null; rm -f /dev/shm/pode_fsm_$(id -u)_$2_pode1*; true
