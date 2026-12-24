#!/usr/bin/env bash
# 판 기록을 저장소의 out/<판>/으로 베낀다. collect.sh <판>...  글 기록은 gz로 줄이고, bag은 참 자세 · AMCL · 경로가 든 채 그대로(압축된 mcap) 둔다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ROOT=${GZ_OUT:-$HOME/gz_runs/person_dodge_1224/order}
for name in "$@"; do
  src=$ROOT/$name; dst=$HERE/out/$name; mkdir -p "$dst/bag"
  for f in meta.txt params.txt place.txt fleet_params.yaml obstacles.yaml nav.yaml verdict.json summary.json items.json items.txt waste.json waste.txt pose_alarms.json pose_alarms.txt legs.csv events.csv fleet_check.json mem.txt judge.txt live_params.txt after.txt person.log eyes_pode1.log eyes_pode2.log eyes_pode3.log; do
    [ -f "$src/$f" ] && cp "$src/$f" "$dst/"; done
  for f in fleet_record.jsonl launch.log monitor.log recovery_probe.csv person.csv; do [ -f "$src/$f" ] && gzip -9 -n -c "$src/$f" > "$dst/$f.gz"; done
  cp "$src"/bag/*.zstd "$src"/bag/metadata.yaml "$dst/bag/"
  du -sh "$dst" | cut -f1 | sed "s/^/$name /"
done
cp "$ROOT/runs.txt" "$HERE/out/runs.txt"
