#!/usr/bin/env bash
# 세 갈래 차례로: 헤드리스 판 띄우고 계획 하나 뽑고 내 프로세스 묶음만 끈다(도메인 84)
set -u
D=$(cd "$(dirname "$0")" && pwd)
E="$D/env.sh"
# 옛 결과가 새 그림에 섞이지 않게 먼저 지운다
rm -f "$D"/plan_*.json "$D"/plan_*_path.csv "$D"/gen/costmap_*.npy "$D"/navfn_precheck.png
nice -n 10 bash "$E" python3 "$D/precheck.py" prep || exit 1
fail=0
for c in s0 s1 s1r m1; do
  setsid nice -n 10 bash "$E" ros2 launch "$D/bench.launch.py" params:="$D/gen/params_$c.yaml" \
    > "$D/gen/launch_$c.log" 2>&1 &
  pid=$!
  echo "case $c launch pid $pid"
  nice -n 10 bash "$E" timeout 90 python3 "$D/precheck.py" query "$c"; rc=$?
  [ $rc = 0 ] || { echo "case $c query rc $rc"; fail=1; }
  kill -INT -- -$pid 2>/dev/null
  for i in $(seq 20); do kill -0 -- -$pid 2>/dev/null || break; sleep 1; done
  kill -KILL -- -$pid 2>/dev/null && echo "case $c killed (KILL)"
  wait $pid 2>/dev/null
done
[ $fail = 0 ] || { echo "멈춤: 실패한 갈래가 있어 그림을 그리지 않음"; exit 1; }
nice -n 10 python3 "$D/plot.py"
