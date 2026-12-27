#!/usr/bin/env bash
# 판 기록을 저장소의 out/<판>/으로 베낀다. collect.sh <판>...  글 기록은 gz로 줄이고, bag(압축된 mcap)은 WSL에만 둔다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ROOT=${GZ_OUT:-$HOME/gz_runs/eta_route_pace_1228}
for name in "$@"; do
  src=$ROOT/$name; dst=$HERE/out/$name; mkdir -p "$dst"
  for f in meta.txt params.txt place.txt fleet_params.yaml obstacles.yaml nav.yaml after.yaml verdict.json summary.json events.csv fleet_check.json mem.txt judge.txt live_params.txt; do
    [ -f "$src/$f" ] && cp "$src/$f" "$dst/"; done
  for f in fleet_record.jsonl launch.log monitor.log; do [ -f "$src/$f" ] && gzip -9 -n -c "$src/$f" > "$dst/$f.gz"; done
  du -sh "$dst" | cut -f1 | sed "s/^/$name /"
done
for f in runs.txt compare.md; do [ -f "$ROOT/$f" ] && cp "$ROOT/$f" "$HERE/out/"; done
exit 0
