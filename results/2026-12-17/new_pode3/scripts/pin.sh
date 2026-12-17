cd ~/ifp_1217_avoid
trap '~/ifp_1217_avoid/stop.sh' EXIT
WAIT_READY=1 READY_TIMEOUT=50 AVOID=drive DOCK_STUB=1 ./start.sh pode3 0.64 0.103 1.5708 | tail -2
P=$(pgrep -f "lib/pode_avoidance/lidar_avoidance" | head -1); L=$(ls -t nav2fleet_real/logs/launch_*.log | head -1); echo "pid $P"
one() { # 이름
  n0=$(grep -c "AVOID TIMING" $L); a=$(cat /proc/$P/task/*/stat | sed 's/.*) //' | awk '{s+=$12+$13} END{print s}'); c0=($(awk '/ctxt/{print $2}' /proc/$P/status)); b=($(head -1 /proc/stat)); t0=$(date +%s.%N)
  for t in /proc/$P/task/*; do echo "${t##*/} $(sed 's/.*) //' $t/stat | awk '{print $12+$13}')"; done > /dev/shm/t0
  sleep 32
  for t in /proc/$P/task/*; do echo "${t##*/} $(sed 's/.*) //' $t/stat | awk '{print $12+$13}')"; done > /dev/shm/t1
  t1=$(date +%s.%N); e=$(cat /proc/$P/task/*/stat | sed 's/.*) //' | awk '{s+=$12+$13} END{print s}'); d=($(head -1 /proc/stat)); tot=0; for i in 1 2 3 4 5 6 7 8; do tot=$((tot+d[i]-b[i])); done
  echo "[$1] avoid cpu $(echo "($e-$a)/($t1-$t0)" | bc -l | cut -c1-5) %  board $((100-100*(d[4]+d[5]-b[4]-b[5])/tot)) %  threads: $(join /dev/shm/t0 /dev/shm/t1 | awk '{d=($3-$2)/32; if(d>0.5) printf "%s:%.0f ", $1,d}')"
  grep "AVOID TIMING" $L | tail -n +$((n0+2)) | sed -E "s/.*TIMING\] //" | python3 -c "
import sys,json
R=[json.loads(l) for l in sys.stdin]; w=sum(r['window_s'] for r in R) or 1
m=sorted((r.get('classify_s') or {}).get('median',0) for r in R)
print('   calls/s %.1f scans/s %.1f classify median %.3f worst %.3f (n=%d)'%(sum(r['calls'] for r in R)/w,sum(r['scans'] for r in R)/w,m[len(m)//2],m[-1],len(R)))"
}
grep -q "Nav2 is active" $L || { echo INVALID no Nav2; exit 1; }
sleep 8; one "켬, 그대로"
taskset -apc 3 $P > /dev/null; one "켬, 회피 노드만 3번 코어에 묶음"
taskset -apc 0-3 $P > /dev/null; one "켬, 다시 풂"
rm -f /dev/shm/t0 /dev/shm/t1
