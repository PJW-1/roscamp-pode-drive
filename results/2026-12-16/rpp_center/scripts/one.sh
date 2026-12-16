#!/usr/bin/env bash
# one.sh 이름 off|on err(m): Gazebo 한 판. AMCL은 err를 준 판에서만 갱신을 멈춘다

D=$(cd "$(dirname "$0")/.." && pwd); name=$1 on=$2 err=$3
. ~/ros2camp/build_center1216/env.sh; . ~/ros2camp/build_center1216/install/setup.bash
over=()
if [ "$err" != 0 ]; then
  printf 'amcl:\n  ros__parameters:\n    update_min_d: 50.0\n    update_min_a: 50.0\n' > "$D/raw/freeze.yaml"
  over=(nav_overrides:="$D/raw/freeze.yaml")
fi
bad='Failed to bring up|failed to send response|Failed to activate'
for try in 1 2 3; do
  setsid ros2 launch fleet_gz_sim one_pode.launch.py start:=W gui:="${GUI:-true}" rviz:=false nav_max_speed:=0.12 \
    rpp_center:="$([ "$on" = on ] && echo true || echo false)" "${over[@]}" > "$D/raw/$name.launch.log" 2>&1 &
  pid=$!
  ok=1
  for _ in $(seq 30); do
    sleep 1
    grep -qE "$bad" "$D/raw/$name.launch.log" && { ok=0; break; }
  done
  [ $ok = 1 ] && break
  echo "$name: 켜기 실패($try번째), 다시 켬"
  kill -INT -- -$pid; sleep 8; kill -TERM -- -$pid 2>/dev/null; sleep 2
done
timeout 180 python3 "$D/scripts/drive.py" "$D/raw/$name" "$err" > "$D/raw/$name.out" 2>&1
tail -1 "$D/raw/$name.out"; grep -h "center:" "$D/raw/$name.launch.log" | cut -c1-200
kill -INT -- -$pid; for _ in $(seq 20); do kill -0 -- -$pid 2>/dev/null || break; sleep 1; done; kill -TERM -- -$pid 2>/dev/null; sleep 2
