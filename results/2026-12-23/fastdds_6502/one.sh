#!/usr/bin/env bash
# 한 판: one.sh <조건 S0|S1|B0> <번호> <CPU 묶음> <도메인>. 이 PC 안에서만 돌고 결과 한 줄을 남긴다
cd "$(dirname "$(readlink -f "$0")")"; source /opt/ros/jazzy/setup.bash; : "${LIBS:?}" "${OUT:?}"
unset ROS_SUPER_CLIENT ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
c=$1 n=$2 cpu=$3; export ROS_DOMAIN_ID=$4 PYTHONUNBUFFERED=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; port=$((11800+$4)); o=$OUT/$c/$n; rm -rf "$o"; mkdir -p "$o"; P=()
lib=$LIBS/lib6_orig; [ "$c" = S1 ] && lib=$LIBS/lib6_fix; ulimit -c 0; taskset -cp "$cpu" $$ > /dev/null
export LD_LIBRARY_PATH=$lib:$LD_LIBRARY_PATH
[ "$c" != B0 ] && { export ROS_DISCOVERY_SERVER=127.0.0.1:$port; /opt/ros/jazzy/bin/fast-discovery-server -i 0 -l 127.0.0.1 -p $port > $o/server.log 2>&1 & P+=($!); sleep 1; }
V=(); for i in 0 1 2 3 4; do LD_PRELOAD=$OUT/evslow.so EV_US=3000 EV_ONE_IN=10 python3 victim.py $i > $o/victim$i.log 2>&1 & V+=($!); done
python3 others.py beat > $o/beat.log 2>&1 & P+=($!); sleep 5; python3 churn2.py $n > $o/churn.log 2>&1 & P+=($!)
grep -m1 -o "/[^ ]*libfastrtps.so.2.14.[0-9]*" /proc/${V[0]}/maps > $o/lib.txt; sleep 60
dead=0; for p in "${V[@]}"; do kill -0 $p 2>/dev/null || dead=$((dead+1)); done
h=0; first=; got=0; for i in 0 1 2 3 4; do a=$(grep -c HANG $o/victim$i.log); b=$(grep -c BACK $o/victim$i.log); [ "$a" -gt "$b" ] && h=$((h+1)); done
first=$(grep -hoE 'HANG.* t=[0-9.]+' $o/victim*.log | grep -oE 't=[0-9.]+' | cut -c3- | sort -n | head -1)
if [ "$h" -gt 0 ] && [ "$n" -le 3 ]; then p=$(grep -h HANG $o/victim*.log | head -1 | grep -oE 'pid [0-9]+' | cut -c5-); timeout 40 gdb -p $p -batch -ex "thread apply all bt 45" > $o/bt.txt 2>&1; fi
echo "$c,$n,$cpu,$h,$dead,${first:-},$(tail -qn1 $o/churn.log | tr -cd 0-9),$(basename "$(cat $o/lib.txt)"),$(basename "$(dirname "$(cat $o/lib.txt)")"),$(cat $o/victim*.log | grep -c BACK)" >> $OUT/runs.csv
kill "${P[@]}" "${V[@]}" 2>/dev/null; sleep 1; kill -9 "${P[@]}" "${V[@]}" 2>/dev/null; true
