#!/bin/bash
# 판 하나의 청소 사건 줄 전체(앞 300자)
f=$HOME/gz_runs/cleaner_v2_gz_rerun/$1/fleet_record.jsonl
grep 'CLEAN_' "$f" | python3 -c '
import sys, json
for l in sys.stdin:
    try: r = json.loads(l)
    except Exception: continue
    s = json.dumps(r, ensure_ascii=False)
    i = s.find("CLEAN_")
    print(str(r.get("t", r.get("stamp", "")))[:10], s[max(0, i-20):i+230])
' | sed -n "${2:-1},${3:-200}p"
