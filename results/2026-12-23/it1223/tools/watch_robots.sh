#!/usr/bin/env bash
# 로봇 세 대 감시(읽기만): 주행 기록의 오류와 프로세스 · 부하 · 온도 · 카메라 송출이 달라질 때만 한 줄씩
one() {
  local n=$1 h=$2
  while true; do
    /usr/bin/ssh -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 "pinky@$h" 'bash -s' <<'R' 2>&1
cd ~/ifp_it1218/nav2fleet_real/logs || exit 1
f=$(ls -t launch_*.log | head -1)
( tail -n 0 -F "$f" 2>/dev/null | sed -u 's/\x1b\[[0-9;]*m//g' | grep -aE --line-buffered 'process has died|Traceback|\[ERROR\]|\[FATAL\]|stale pose|start pose|Failed to read motor' | grep -avE --line-buffered 'in node halt' | cut -c1-230 | awk '{k=$0; gsub(/[0-9.]+/,"",k); n=systime(); if (n-l[k]>30) {l[k]=n; print; fflush()}}' ) &
p=$!; trap 'pkill -P $p; kill $p' EXIT
old=; hot=
while sleep 5; do
  m=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo); c=$(($(cat /sys/class/thermal/thermal_zone0/temp) / 1000)); l=$(cut -d' ' -f1 /proc/loadavg)
  # 오르내리며 되풀이해 알리지 않게, 한 번 알린 뒤에는 79도까지 식어야 풀린다
  if [ $c -ge 88 ]; then hot=' 온도위험'; elif [ $c -ge 85 ]; then [ "$hot" = ' 온도위험' ] || hot=' 온도높음'; elif [ $c -le 79 ]; then hot=; fi
  s="fsm $(pgrep -fc '[p]ode_fsm_node') nav2 $(pgrep -fc '[c]omponent_container_isolated') 카메라 $(pgrep -fc '[g]st-launch') bag $(pgrep -fc '[r]os2 bag record')$hot$([ $m -lt 300 ] && echo ' 메모리부족')$(awk -v l=$l 'BEGIN{if (l>12) printf " 부하높음"}')"
  [ "$s" = "$old" ] || { echo "$s (온도 ${c}도, 메모리 ${m}MB, 부하 $l)"; old=$s; }
done
R
    echo "접속 끊김, 다시 붙는다"; sleep 3
  done | while IFS= read -r x; do echo "$(date +%T) [$n] $x"; done
}
trap 'kill 0' EXIT
one pode1 192.168.2.200 & one pode2 192.168.2.201 & one pode3 192.168.2.11 & wait
