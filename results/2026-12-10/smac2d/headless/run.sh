#!/usr/bin/env bash
# Smac 2D 헤드리스 비교(가): 갈래마다 bench.launch.py를 띄우고 plan_compare.py로 25 다리 x REPEAT회를 잰다.
#   source ~/ros2camp/academy_1207_pm/simenv.sh 74; source ~/gg_build/smac2d-1210/install/setup.bash; bash run.sh [REPEAT]
#   (집 PC는 simenv 대신 다른 도메인 + ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, 설치 폴더는 그 PC의 것)
# 원자료: $OUT(기본 ~/gz_runs/smac2d_2026-12-10/headless)/<갈래>.{csv,paths.jsonl,table.md,launch.log,params.yaml}
# 라티스 브랜치 results/2026-12-09/lattice_prep/run.sh를 옮겼다(측정만 plan_compare.py, 요약 끝 코드는 summarize.py)
set -u
here=$(cd "$(dirname "$0")" && pwd)
repeat=${1:-20}
out=${OUT:-$HOME/gz_runs/smac2d_2026-12-10/headless}
case ${ROS_DOMAIN_ID:-} in ''|6|81|84) echo "use simenv.sh <sim domain> first"; exit 2 ;; esac
[ "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" = LOCALHOST ] || { echo "need LOCALHOST discovery"; exit 2; }
# 디스커버리 서버 · 정적 피어가 남아 있으면 도메인이 달라도 실물 망과 섞일 수 있다
for var in ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_SUPER_CLIENT; do
  [ -z "${!var:-}" ] || { echo "$var is set: use simenv.sh"; exit 2; }
done
# 실물 토픽이 보이면 멈춘다
if ros2 topic list 2>/dev/null | grep -q '^/pode'; then
  echo "pode topics visible on domain $ROS_DOMAIN_ID: stop"; exit 3
fi
mkdir -p "$out" || exit 1
# 지난 요약이 이번 판으로 읽히지 않게 지운다
rm -f "$out/summary.md"
pg=
mp=
# 내가 띄운 launch 그룹과 측정만 끈다(도중에 끊겨도)
cleanup() {
  # 뒤에서 돈 측정은 SIGINT를 무시하므로 TERM으로 끈다
  [ -z "$mp" ] || { kill -TERM "$mp" 2>/dev/null; wait "$mp" 2>/dev/null; mp=; }
  # mp를 적기 전에 신호가 온 경우: 이 셸이 띄운 측정을 찾아 끈다
  pkill -TERM -P $$ -f plan_compare.py 2>/dev/null
  # launch도 같다: setsid가 그대로 실행되므로 자식 PID가 곧 그룹 번호다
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
variants=${VARIANTS:-navfn smac2d}
# 한 갈래라도 끝까지 못 돌면 판 전체 끝 코드를 1로 둔다
fail=0
for v in $variants; do
  # 지난 판의 결과가 이번 판으로 읽히지 않게 지운다
  rm -f "$out/$v.csv" "$out/$v.paths.jsonl" "$out/$v.table.md" "$out/$v.rss" "$out/$v.rc" "$out/$v.load"
  if ! python3 "$here/bench_params.py" "$v" > "$out/$v.params.yaml"; then
    echo "params_failed" > "$out/$v.rc"; echo "$v params failed"; fail=1; continue
  fi
  setsid ros2 launch "$here/bench.launch.py" params:="$out/$v.params.yaml" > "$out/$v.launch.log" 2>&1 < /dev/null &
  pg=$!
  ok=
  for _ in $(seq 60); do
    if ros2 lifecycle get /pode1/planner_server 2>/dev/null | grep -q '^active'; then ok=1; break; fi
    sleep 1
  done
  if [ -n "$ok" ]; then
    # costmap(1 Hz)이 지도와 keepout 마스크를 받을 때까지
    sleep 5
    # 판정에 쓰지 않는 기록: planner_server 메모리(KB)
    pp=$(pgrep -g "$pg" -f 'nav2_planner/planner_server' | head -1)
    [ -z "$pp" ] || echo "rss_kb_before $(ps -o rss= -p "$pp")" > "$out/$v.rss"
    # 판정에 쓰지 않는 기록: PC 부하(1 · 5 · 15분 평균)
    echo "load_before $(cut -d' ' -f1-3 /proc/loadavg)" > "$out/$v.load"
    # 측정은 뒤에서 돌리고 wait로 기다린다(신호가 오면 trap이 바로 돈다)
    python3 "$here/plan_compare.py" --ns pode1 --repeat "$repeat" --label "$v" \
      --out "$out/$v.csv" --paths "$out/$v.paths.jsonl" > "$out/$v.table.md" 2> "$out/$v.plan_time.log" &
    mp=$!
    wait "$mp"
    rc=$?
    mp=
    echo "$rc" > "$out/$v.rc"
    echo "$v plan_time rc=$rc"
    [ "$rc" -eq 0 ] || fail=1
    [ -z "$pp" ] || echo "rss_kb_after $(ps -o rss= -p "$pp")" >> "$out/$v.rss"
    echo "load_after $(cut -d' ' -f1-3 /proc/loadavg)" >> "$out/$v.load"
  else
    echo "$v planner_server not active in 60 s"
    echo "not_active" > "$out/$v.rc"
    fail=1
  fi
  cleanup || exit 4
done
# 요약 끝 코드: 0 = Smac 2D 실패 다리 0, 1 = 실패 다리 있음, 2 = 끝까지 못 돎
python3 "$here/summarize.py" "$out" > "$out/summary.md"
src=$?
cat "$out/summary.md"
[ "$fail" = 0 ] || exit 2
exit "$src"
