#!/usr/bin/env bash
# G9b 1단계 판 폴더에서 판정 · 원인에 쓴 줄만 뽑는다(읽기만)
set -eu
R=$HOME/gz_runs/cleaner_yield_gz_s1
O=/mnt/c/Users/pjw/ros2camp/wt/w7-yield1s/results/2026-12-06/cleaner_yield_gz/runs_s1/extracts
mkdir -p "$O"
cp "$R/rtf_runs.txt" "$O/rtf_runs.txt"
for f in "$R"/code_*.txt; do echo "== $(basename "$f")"; cat "$f"; done > "$O/code_checks.txt"
: > "$O/run_meta.txt"
for r in "$R"/fleet8_* "$R"/p3park_*; do
  [ -d "$r" ] || continue
  n=$(basename "$r")
  { head -1 "$r/run_meta.txt"; tail -1 "$r/run_meta.txt"; } >> "$O/run_meta.txt"
done
# 3.5 적을 것: 사건 수
{
  echo "run CLEAN_LINE_SPLIT CLEAN_HOME_PULLED CLEAN_HOME CLEAN_LINE_DEFERRED CLEAN_LINE_SKIPPED CLEAN_OBSTACLE"
  for r in "$R"/fleet8_* "$R"/p3park_*; do
    [ -d "$r" ] || continue
    e=$r/end_watch.jsonl
    echo "$(basename "$r") $(grep -c '"CLEAN_LINE_SPLIT"' "$e" || true) $(grep -c '"CLEAN_HOME_PULLED"' "$e" || true) $(grep -c '"CLEAN_HOME"' "$e" || true) $(grep -c '"CLEAN_LINE_DEFERRED"' "$e" || true) $(grep -c '"CLEAN_LINE_SKIPPED"' "$e" || true) $(grep -c '"CLEAN_OBSTACLE"' "$e" || true)"
  done
} > "$O/event_counts.txt"
# 바퀴 끝 줄(관제가 센 덮음 · 나눈 칸)
grep -H '"CLEAN_LAP_DONE"' "$R"/fleet8_*/end_watch.jsonl "$R"/p3park_*/end_watch.jsonl | sed "s#$R/##" > "$O/lap_done.txt"
# 청소 로봇 사건(구역 사건 뺌): fleet8 줄 8 ~ 13 구간, p3park 줄 11 뒤
for n in fleet8_baseline_1 fleet8_baseline_2 fleet8_stage1_1 fleet8_stage1_2 fleet8_stage1_3 fleet8_stage1_4 fleet8_stage1_5; do
  echo "== $n"
  grep '"source": "pode3"' "$R/$n/end_watch.jsonl" | grep -v CLEAN_ZONE | awk -F'"t": ' '{split($2,a,","); if (a[1]+0>=125 && a[1]+0<=300) print}'
done > "$O/fleet8_cleaner_events_125_300.txt"
for n in p3park_baseline_3 p3park_stage1_1 p3park_stage1_2 p3park_stage1_3; do
  echo "== $n"
  grep '"source": "pode3"' "$R/$n/end_watch.jsonl" | grep -v CLEAN_ZONE | awk -F'"t": ' '{split($2,a,","); if (a[1]+0>=89) print}'
done > "$O/p3park_cleaner_events_after_89.txt"
# 관제가 보낸 줄 다리 경로(줄 9 ~ 13)
for r in "$R"/fleet8_* "$R"/p3park_*; do
  [ -d "$r" ] || continue
  echo "== $(basename "$r")"
  grep '"out": "MoveCmd"' "$r/fleet_record.jsonl" | grep -E '"clean_line_(9|10|11|12|13)"' | python3 -c '
import sys, json
for l in sys.stdin:
    d = json.loads(l)
    print(d["t"], d["target_id"], [(round(p[0], 3), round(p[1], 3)) for p in d["path"]])
'
done > "$O/line_leg_paths_9_13.txt"
ls -la "$O"
