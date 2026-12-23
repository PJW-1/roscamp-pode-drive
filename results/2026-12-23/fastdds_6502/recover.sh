#!/usr/bin/env bash
# 감시 · 복구 한 판: recover.sh <이름> <hang|gap|cut|normal> <초> <도메인> <CPU 묶음>. 이 PC 안에서만 돈다
#   hang: 고치기 전 라이브러리로 진짜 교착을 일으킨다. gap: hang에 더해, 판정 뒤 통신이 끊긴 사이 Nav2에 새 목표가 들어온다(gap_nav.py). cut: 25초 뒤 heartbeat만 40초 끊는다. normal: 고친 라이브러리로 토픽 만들고 없애기만 계속
cd "$(dirname "$(readlink -f "$0")")"; H=$PWD; : "${LIBS:?}" "${OUT:?}" "${WS:?}" "${FSM_SRC:?}"
source /opt/ros/jazzy/setup.bash; source /home/ane/ros2camp/build_it1218/install/setup.bash; source $WS/install/setup.bash
unset ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; ulimit -c 0
export FSM_TEST=$FSM_SRC/pode/pode_fsm/test ROS_DOMAIN_ID=$4 PYTHONUNBUFFERED=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; port=$((11800+$4)); o=$OUT/$1; rm -rf "$o"; mkdir -p "$o"; P=()
taskset -cp "$5" $$ > /dev/null; export ROS_DISCOVERY_SERVER=127.0.0.1:$port; base=$LD_LIBRARY_PATH; export LD_LIBRARY_PATH=$LIBS/lib6_fix:$base
/opt/ros/jazzy/bin/fast-discovery-server -i 0 -l 127.0.0.1 -p $port > $o/server.log 2>&1 & P+=($!); sleep 1
[ "$2" = gap ] && export GAP=$o
python3 $([ "$2" = gap ] && echo gap_nav.py || echo watch_nav.py) > $o/nav.log 2>&1 & NAV=$!; P+=($NAV)
CUT=$([ "$2" = cut ] && echo "25 40") python3 fleet_side.py $o/fleet.jsonl > $o/fleet.log 2>&1 & FL=$!; P+=($FL)
env=(LD_LIBRARY_PATH=$LIBS/lib6_orig:$base); [ "$2" = normal ] && env=(LD_LIBRARY_PATH=$LIBS/lib6_fix:$base)
sed "s/@S@/0/;s/@N@/50000000/" ann.xml.in > $o/ann.xml
[ "$2" != cut ] && env+=(LD_PRELOAD=$LIBS/../evslow_only.so EV_US=3000 EV_ONE_IN=10 EV_ONLY=pode_fsm_node FASTRTPS_DEFAULT_PROFILES_FILE=$o/ann.xml)
setsid env "${env[@]}" ros2 launch pode_fsm pode_fsm.launch.py namespace:=pode1 loc_trust:=false fsm_watch:=true fsm_hang_dir:=$o/hang > $o/launch.log 2>&1 & L=$!; P+=($L)
sleep 15; W=$(pgrep -g $L -f lib/pode_fsm/pode_fsm_watch | head -1); echo "$NAV $FL $W" > $o/pids.txt; pgrep -g $L -f lib/pode_fsm/pode_fsm_node | head -1 >> $o/pids.txt
grep -m1 -o "/[^ ]*libfastrtps.so.2.14.[0-9]*" /proc/$(tail -1 $o/pids.txt)/maps > $o/lib.txt
[ "$2" != cut ] && { python3 churn_client.py 7 /pode1/pode_fsm > $o/churn.log 2>&1 & CH=$!; P+=($CH); }
end=$((SECONDS+$3)); while [ $SECONDS -lt $end ]; do sleep 1
  # 교착 판은 다시 뜨면 토픽 없애기를 멈추고 다음 목표를 본다
  if [[ "$2" = hang || "$2" = gap ]] && [ -n "${CH:-}" ] && grep -q "restarting pode_fsm" $o/launch.log; then kill $CH; CH=; end=$((SECONDS+45)); fi; done
for p in $NAV $FL $W; do kill -0 $p 2>/dev/null && echo "$p 살아 있음"; done > $o/alive.txt; pgrep -g $L -f lib/pode_fsm/pode_fsm_node | head -1 > $o/fsm_after.txt
kill -INT -- -$L 2>/dev/null; sleep 3; kill -TERM -- -$L 2>/dev/null; sleep 1; kill -KILL -- -$L 2>/dev/null; kill "${P[@]}" 2>/dev/null; sleep 1; kill -9 "${P[@]}" 2>/dev/null; rm -f /dev/shm/pode_fsm_$(id -u)_$4_pode1*; true
