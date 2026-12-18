#!/usr/bin/env bash
# early_yield Gazebo 5판(README 2.4절): 자리 1 · 2 · 3 · 1 · 1을 창 없이 차례로. 무효면 같은 자리로 두 번까지 다시 돈다.
# 접촉이나 격리가 나면(무효 판 포함) 그 판에서 멈춘다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ROOT=${GZ_OUT:-$HOME/gz_runs/early_yield_1218}
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "${SRC:-$HOME/gg_build/early_yield_1218/src}/install/local_setup.bash" || exit 1  # items.py · waste.py가 쓴다
verdict() {  # 이 판의 판정: stop(접촉 · 격리) · invalid · ok
  python3 - "$ROOT" "$1" <<'PY'
import json, sys
from pathlib import Path
mine = Path(sys.argv[1]) / sys.argv[2] / "verdict.json"
v = json.loads(mine.read_text()) if mine.exists() else {}
fails = v.get("fails") or (["접촉"] if v.get("contacts") else [])
print({"fails": fails, "valid": v.get("valid")}, file=sys.stderr)
print("stop" if any(f in ("접촉", "격리") for f in fails) else "ok" if v.get("valid") else "invalid")
PY
}
n=0
for k in 1 2 3 1 1; do
  n=$((n + 1))
  for again in "" b c; do
    name=ey_$n$again
    bash "$HERE/run.sh" "$name" "$k" || { echo "$name: run.sh failed"; exit 1; }
    for tool in items waste; do python3 "$HERE/$tool.py" "$ROOT/$name" > "$ROOT/$name/$tool.txt" 2>&1 || { echo "$tool failed:"; tail -3 "$ROOT/$name/$tool.txt"; }; done
    python3 "$HERE/peer_log.py" "$ROOT/$name" > "$ROOT/$name/peer_log.txt" 2>&1
    said=$(verdict "$name"); echo "== $name layout $k $said $(date +%T)"
    [ "$said" = stop ] && { echo "contact or isolation: stopped"; exit 0; }
    [ "$said" = ok ] && break
    [ "$again" = c ] && { echo "invalid three times: stopped"; exit 0; }
  done
done
echo "batch done $(date +%T)"
