#!/usr/bin/env bash
# 장애물 3개 판 셋을 창 없이 차례로. 무효면 같은 자리로 두 번까지 다시 돈다. 같은 실패가 두 번(run1과 무효 판의 접촉 · 격리 포함)이면 멈춘다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ROOT=${GZ_OUT:-$HOME/gz_runs/real1217_1218}
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "${SRC:-$HOME/gg_build/real1217_1218/src}/install/local_setup.bash" || exit 1  # items.py · waste.py가 쓴다
verdict() {  # 앞 판까지의 실패를 세어 stop · invalid · ok 가운데 하나를 찍는다
  python3 - "$ROOT" "$1" <<'PY'
import json, sys
from collections import Counter
from pathlib import Path
root, name, count = Path(sys.argv[1]), sys.argv[2], Counter()
for f in sorted(root.glob("*/verdict.json")):
    v = json.loads(f.read_text())
    f_name, fails = f.parent.name, v.get("fails") or (["접촉"] if v.get("contacts") else [])
    # run1(장애물 4개)과 무효 판은 접촉 · 격리만 센다
    count.update(f for f in fails if (v.get("valid") and f_name != "run1") or f in ("접촉", "격리"))
mine = root / name / "verdict.json"
valid = mine.exists() and json.loads(mine.read_text()).get("valid")
print("stop" if max(count.values(), default=0) >= 2 else "ok" if valid else "invalid", dict(count), file=sys.stderr)
print("stop" if max(count.values(), default=0) >= 2 else "ok" if valid else "invalid")
PY
}
for k in 1 2 3; do
  for again in "" b c; do
    name=box3_$k$again
    bash "$HERE/run.sh" "$name" "$k" || { echo "$name: run.sh failed"; exit 1; }
    for tool in items waste; do python3 "$HERE/$tool.py" "$ROOT/$name" > "$ROOT/$name/$tool.txt" 2>&1 || { echo "$tool failed:"; tail -3 "$ROOT/$name/$tool.txt"; }; done
    said=$(verdict "$name"); echo "== $name $said $(date +%T)"
    [ "$said" = stop ] && { echo "same failure twice: stopped"; exit 0; }
    [ "$said" = ok ] && break
    [ "$again" = c ] && { echo "invalid three times: stopped"; exit 0; }
  done
done
echo "batch done $(date +%T)"
