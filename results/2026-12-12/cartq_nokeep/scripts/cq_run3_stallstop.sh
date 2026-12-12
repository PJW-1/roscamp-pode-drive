#!/bin/bash
# cartq 3판만 돌고, 청소 로봇이 사건 없이 시뮬 60 s 넘게 서 있으면 부모(실행기) → run_cell.sh → launch 순서로 멈춘다
CQK_RUNS=3 bash /mnt/c/Users/pjw/ros2camp/wt/cartq-nokeep-1212/results/2026-12-12/cartq_nokeep/scripts/run_cartq_nokeep.sh &
RUNNER=$!
F=$HOME/gz_runs/cqk1212_3/cartq_new_1/fleet_record.jsonl
until [ -f "$F" ] || ! kill -0 $RUNNER 2>/dev/null; do sleep 2; done
echo "run 3 record started $(date +%T)"
while kill -0 $RUNNER 2>/dev/null; do
  sleep 5
  [ -f "$F" ] || continue
  read -r now last ended < <(python3 - "$F" <<'PY'
import json, sys
now = last = 0.0; ended = 0
for l in open(sys.argv[1]):
    if not l.startswith('{"t"'): continue
    try: d = json.loads(l)
    except Exception: continue
    now = d["t"]
    if d.get("out") == "EventOut" and d.get("robot") == "pode3":
        last = d["t"]
        if d.get("code") in ("CLEAN_LAPS_END",): ended = 1
print(now, last, ended)
PY
)
  [ "$ended" = 1 ] && { echo "run 3 laps end at sim $last"; wait $RUNNER; break; }
  if python3 -c "import sys; sys.exit(0 if float('$now') - float('$last') > 60 and float('$last') > 0 else 1)"; then
    echo "run 3 stalled: no pode3 event since sim $last (now $now), stopping parent first $(date +%T)"
    CELL=$(pgrep -P $RUNNER -f run_cell.sh | head -1)
    kill -TERM $RUNNER
    [ -n "$CELL" ] && kill -INT $CELL
    sleep 3
    for p in $(pgrep -f "^timeout -s INT -k 60 20m ros2 launch fleet_gz_sim"); do kill -INT -$(ps -o pgid= -p $p | tr -d ' ') 2>/dev/null; done
    for k in $(seq 1 60); do { [ -n "$CELL" ] && kill -0 $CELL 2>/dev/null; } || break; sleep 2; done
    echo "stopped $(date +%T)"
    break
  fi
done
wait $RUNNER 2>/dev/null
tail -3 $HOME/gz_runs/cqk1212.log
