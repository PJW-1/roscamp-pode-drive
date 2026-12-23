#!/usr/bin/env bash
# N3: 고치기 전 라이브러리의 진짜 pode_fsm 4개에 ros2 param get을 되풀이한다: param_loop.sh <이름> <지연 us, 0이면 없음> <초> <도메인> <CPU 묶음>
cd "$(dirname "$(readlink -f "$0")")"; : "${LIBS:?}" "${OUT:?}" "${WS:?}"
source /opt/ros/jazzy/setup.bash; source /home/ane/ros2camp/build_it1218/install/setup.bash; source $WS/install/setup.bash
unset ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; ulimit -c 0; taskset -cp "$5" $$ > /dev/null
export ROS_DOMAIN_ID=$4 PYTHONUNBUFFERED=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; port=$((11800+$4)); o=$OUT/$1; rm -rf "$o"; mkdir -p "$o"; P=(); V=()
export ROS_DISCOVERY_SERVER=127.0.0.1:$port; base=$LD_LIBRARY_PATH; export LD_LIBRARY_PATH=$LIBS/lib6_orig:$base
/opt/ros/jazzy/bin/fast-discovery-server -i 0 -l 127.0.0.1 -p $port > $o/server.log 2>&1 & P+=($!); sleep 1
python3 beat_pub.py > $o/beat.log 2>&1 & P+=($!)
slow=(); [ "$2" != 0 ] && slow=(LD_PRELOAD=$LIBS/../evslow.so EV_US=$2 EV_ONE_IN=10)
for i in 1 2 3 4; do env "${slow[@]}" $WS/install/pode_fsm/lib/pode_fsm/pode_fsm_node --ros-args -r __node:=pode_fsm -r __ns:=/pode$i -p robot_id:=pode$i -p no_motion:=true -p loc_trust:=false -p beat_file:=$o/beat$i -r /tf:=tf -r /tf_static:=tf_static > $o/fsm$i.log 2>&1 & V+=($!); done
sleep 10; grep -m1 -o "/[^ ]*libfastrtps.so.2.14.[0-9]*" /proc/${V[0]}/maps > $o/lib.txt
for i in 1 2 3 4; do ( while :; do r=$(ROS_SUPER_CLIENT=TRUE timeout 15 ros2 param get --no-daemon --spin-time 1.5 /pode$i/pode_fsm lean_timers 2>&1); case $r in *"value is"*) echo ok ;; *) echo "실패 ${r:0:120}" ;; esac; done > $o/get$i.log 2>&1 ) & P+=($!); done
end=$((SECONDS+$3)); while [ $SECONDS -lt $end ]; do sleep 1; python3 - "$o" "${V[@]}" <<'PY'
import sys, time, os
o, pids = sys.argv[1], sys.argv[2:]; now = time.monotonic()
for i, p in enumerate(pids, 1):
    try: at = float(open(f"{o}/beat{i}").read().split()[3])
    except (OSError, IndexError, ValueError): continue
    if at and now - at > 5: open(f"{o}/silent.log", "a").write(f"{time.strftime('%T')} pode{i} pid {p} {now-at:.1f} s 살아있음={os.path.exists('/proc/'+p)}\n")
PY
  if [ -e $o/silent.log ] && [ ! -e $o/bt.txt ]; then p=$(tail -1 $o/silent.log | grep -oE 'pid [0-9]+' | cut -c5-); timeout 60 gdb -p $p -batch -nx -ex "thread apply all bt 60" > $o/bt.txt 2>&1; fi; done
dead=0; for p in "${V[@]}"; do kill -0 $p 2>/dev/null || dead=$((dead+1)); done
hung=$(python3 -c "
import time; n=0
for i in range(1,5):
    at=float(open('$o/beat%d'%i).read().split()[3]); n+= time.monotonic()-at>5
print(n)")
echo "$1 지연 $2 us, $3 s: param get 성공 $(cat $o/get*.log | grep -c '^ok') 실패 $(cat $o/get*.log | grep -c '^실패'), 끝까지 멈춘 pode_fsm $hung/4, 꺼짐 $dead, $(cat $o/lib.txt)" | tee $o/result.txt
kill "${P[@]}" "${V[@]}" 2>/dev/null; sleep 1; pkill -P $$ 2>/dev/null; kill -9 "${P[@]}" "${V[@]}" 2>/dev/null; true
