#!/usr/bin/env bash
# D2 헤드리스 판: 갈래(README 1.1) x 장면(map, cart_side, cart_aisle)마다 planner_server를 새로 띄우고
# plan_lattice.py로 다리마다 REPEAT(기본 3)번 잰다. 끝에 summarize.py가 표와 chosen_lattice.yaml을 낸다.
#   WSL: source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source ~/gg_build/smacreal/install/local_setup.bash
#        export ROS_DOMAIN_ID=95; HEAVY_SLOT_ONLY=2 bash ~/ros2camp/heavy_slot.sh bash run.sh [REPEAT]
# results/2026-12-11/narrow_gap_costmap/headless/run.sh를 옮겼다(장면 고리, 켜는 시간 기록, 기다림 300 s).
# 원자료: $OUT(기본 이 폴더 runs/)/<갈래>.<장면>.{csv,paths.jsonl,table.md,launch.log,params.yaml,rc,start,rss}
set -u
here=$(cd "$(dirname "$0")" && pwd)
repeat=${1:-3}
out=${OUT:-$here/runs}
case ${ROS_DOMAIN_ID:-} in ''|6|81|84) echo "set a bench ROS_DOMAIN_ID first"; exit 2 ;; esac
[ "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" = LOCALHOST ] || { echo "need LOCALHOST discovery"; exit 2; }
for var in ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_SUPER_CLIENT; do
  [ -z "${!var:-}" ] || { echo "$var is set: use simenv.sh"; exit 2; }
done
if ros2 topic list 2>/dev/null | grep -q '^/pode'; then
  echo "pode topics visible on domain $ROS_DOMAIN_ID: stop"; exit 3
fi
mkdir -p "$out" || exit 1
rm -f "$out/summary.md"
python3 "$here/make_maps.py" "$out/maps" || exit 1
pg=
mp=
cleanup() {
  [ -z "$mp" ] || { kill -TERM "$mp" 2>/dev/null; wait "$mp" 2>/dev/null; mp=; }
  pkill -TERM -P $$ -f plan_lattice.py 2>/dev/null
  [ -n "$pg" ] || pg=$(pgrep -P $$ -f bench.launch.py | head -1)
  [ -n "$pg" ] || return 0
  kill -INT -- "-$pg" 2>/dev/null
  for _ in $(seq 20); do kill -0 "$pg" 2>/dev/null || break; sleep 0.5; done
  kill -KILL -- "-$pg" 2>/dev/null
  wait "$pg" 2>/dev/null
  pgrep -g "$pg" > /dev/null && { echo "leftover processes in group $pg"; pg=; return 1; }
  pg=
}
trap 'cleanup; exit 130' INT TERM
trap cleanup EXIT
variants=${VARIANTS:-navfn L1 L1s L1r L1g0}
scenes=${SCENES:-map cart_side cart_aisle}
fail=0
for v in $variants; do
  heading=$(python3 -c "import sys; sys.path.insert(0, '$here'); import bench_params as b; print(b.VARIANTS['$v'][1])") || { fail=1; continue; }
  for s in $scenes; do
    t="$v.$s"
    rm -f "$out/$t".{csv,paths.jsonl,table.md,rss,rc,start,launch.log,plan.log}
    map="$here/../../../tools/real_pode/maps/arena_v7_a1.yaml"
    [ "$s" = map ] || map="$out/maps/map_$s.yaml"
    if ! python3 "$here/bench_params.py" "$v" "$(realpath "$map")" > "$out/$t.params.yaml"; then
      echo "params_failed" > "$out/$t.rc"; echo "$t params failed"; fail=1; continue
    fi
    setsid ros2 launch "$here/../../2026-12-11/narrow_gap_costmap/headless/bench.launch.py" \
      params:="$out/$t.params.yaml" > "$out/$t.launch.log" 2>&1 < /dev/null &
    pg=$!
    t0=$(date +%s.%N)
    ok=
    for _ in $(seq 300); do
      if ros2 lifecycle get /pode1/planner_server 2>/dev/null | grep -q '^active'; then ok=1; break; fi
      sleep 1
    done
    if [ -n "$ok" ]; then
      echo "active_s $(awk -v a="$(date +%s.%N)" -v b="$t0" 'BEGIN { printf "%.1f", a - b }')" > "$out/$t.start"
      sleep 5  # costmap(1 Hz)이 지도와 keepout 마스크를 받을 때까지
      pp=$(pgrep -g "$pg" -f 'nav2_planner/planner_server' | head -1)
      [ -z "$pp" ] || echo "rss_kb_before $(ps -o rss= -p "$pp")" > "$out/$t.rss"
      python3 "$here/plan_lattice.py" --ns pode1 --heading "$heading" --scene "$s" --repeat "$repeat" \
        --label "$v" --out "$out/$t.csv" --paths "$out/$t.paths.jsonl" > "$out/$t.table.md" 2> "$out/$t.plan.log" &
      mp=$!
      wait "$mp"
      rc=$?
      mp=
      echo "$rc" > "$out/$t.rc"
      echo "$t rc=$rc $(cat "$out/$t.start")"
      [ "$rc" -eq 0 ] || fail=1
      [ -z "$pp" ] || echo "rss_kb_after $(ps -o rss= -p "$pp")" >> "$out/$t.rss"
    else
      echo "$t planner_server not active in 300 s"
      echo "not_active" > "$out/$t.rc"
      fail=1
    fi
    cleanup || exit 4
  done
done
python3 "$here/summarize.py" "$out" > "$out/summary.md"
src=$?
cat "$out/summary.md"
[ "$fail" = 0 ] || exit 2
exit "$src"
