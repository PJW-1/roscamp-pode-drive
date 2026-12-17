#!/usr/bin/env bash
# 새 pode3을 세워 둔 채 회피 사본을 띄워 CPU와 토픽을 본다.  stand_test.sh on|off
# 관제를 띄우지 않고 우리 PC의 디스커버리 서버(192.168.0.252)만 써서, 다른 관제의 명령이 들어오지 않는다
set -uo pipefail
here=$(dirname "$(readlink -f "$0")") mode=$1 host=pinky@192.168.0.11 pc_ws=${PC_WS:?np3_lean/install/local_setup.bash}
case $mode in on) sw= ;; off) sw="NO_JSP=0 NO_JOINT_STATES=0 POSE_RELAY=0 WATCHDOG_CPP=0 NAV_LEAN=0 AVOID_CORE=off" ;; *) exit 2 ;; esac
r() { ssh -o BatchMode=yes -o ConnectTimeout=8 "$host" "$@"; }
trap 'r "~/ifp_1217_avoid/stop.sh"' EXIT
echo "## $mode $(date +%T)"
r "cd ~/ifp_1217_avoid && $sw WAIT_READY=1 READY_TIMEOUT=90 AVOID=drive DOCK_STUB=1 ./start.sh pode3 0.12 0.103 1.5708" | tail -8
sleep 30
r "python3 - 45" < "$here/proc_cpu.py" &
wait $!
(set +u; unset ROS_SUPER_CLIENT; source /opt/ros/jazzy/setup.bash; source "$pc_ws"
 export ROS_DOMAIN_ID=6 ROS_DISCOVERY_SERVER=192.168.0.252:11811 ROS_SUPER_CLIENT=TRUE RMW_IMPLEMENTATION=rmw_fastrtps_cpp
 timeout 40 python3 "$here/stand_check.py" pode3 15)
r 'L=$(ls -t ~/ifp_1217_avoid/nav2fleet_real/logs/launch_*.log | head -1); echo "log $L $(wc -c < $L) B"; echo "died: $(grep -c "process has died" $L)  error: $(grep -cE "\[ERROR\]|Traceback" $L)  MAP UNAVAILABLE: $(grep -c "MAP UNAVAILABLE" $L)"; grep -E "\[ERROR\]|Traceback|process has died" $L | head -5 | cut -c1-220; grep "AVOID TIMING" $L | tail -n 12 | sed -E "s/.*TIMING\] //" | python3 -c "
import sys, json
R = [json.loads(x) for x in sys.stdin]; w = sum(r[\"window_s\"] for r in R) or 1
m = sorted((r.get(\"classify_s\") or {}).get(\"median\", 0) for r in R)
print(\"avoid calls/s %.1f scans/s %.1f classify median %.3f s worst window %.3f s (n=%d)\" % (sum(r[\"calls\"] for r in R)/w, sum(r[\"scans\"] for r in R)/w, m[len(m)//2], m[-1], len(R)))"'
