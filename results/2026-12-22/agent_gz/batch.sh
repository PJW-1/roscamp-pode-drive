#!/usr/bin/env bash
# 한 칸의 6판을 차례로: batch.sh <rule|agent> [판 이름 ...]   (기본 A1 B1 A2 B2 A3 B3, 에이전트 칸은 이름 끝에 g)
# 무효면 같은 이름에 b · c를 붙여 두 번까지 다시 돈다. 멈춤 규칙은 README 2.3(같은 까닭의 무효 두 번 잇달아, 같은 고장 · 같은 접촉 두 판)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ROOT=${GZ_OUT:-$HOME/gz_runs/agentgz}
ARM=$1; shift
[[ $ARM =~ ^(rule|agent)$ ]] || { echo "usage: batch.sh <rule|agent> [names]"; exit 2; }
names=${*:-A1 B1 A2 B2 A3 B3}
check() {  # 앞 판까지를 보고 stop · invalid · ok를 찍는다
  python3 - "$ROOT" "$1" <<'PY'
import json, re, sys
from collections import Counter
from pathlib import Path
root, name = Path(sys.argv[1]), sys.argv[2]
mine = root / name / "faults.json"
run = json.loads(mine.read_text())["run"] if mine.exists() else {"valid": False, "why": ["no faults.json"]}
hits = Counter()
for f in sorted(root.glob("*/faults.json")):
    for fault in json.loads(f.read_text())["faults"]:
        for pair in fault.get("contacts") or {}:
            hits[(fault["kind"], pair)] += 1
same = [k for k, n in hits.items() if n >= 2]
print(json.dumps({"valid": run["valid"], "why": run.get("why"), "same_contact_twice": same}, ensure_ascii=False), file=sys.stderr)
why = sorted({re.sub(r"[-0-9.]+", "#", w) for w in run.get("why") or []})  # 숫자를 지워 같은 까닭끼리 같게
print("stop" if same else "ok" if run["valid"] else "invalid:" + "|".join(why).replace(" ", "_"))
PY
}
last_why=
for base in $names; do
  kind=${base:0:1}; idx=${base:1:1}; [ "$ARM" = agent ] && base=${base}g
  for again in "" b c; do
    name=$base$again
    bash "$HERE/run.sh" "$name" "$kind" "$idx" "$ARM" || { echo "$name: run.sh failed"; exit 1; }
    said=$(check "$name"); echo "== $name $said $(date +%T)"
    [ "$said" = stop ] && { echo "same contact twice: stopped"; exit 0; }
    [ "$said" = ok ] && { last_why=; break; }
    [ "$said" = "$last_why" ] && { echo "same invalid reason twice in a row: stopped"; exit 0; }
    last_why=$said
    [ "$again" = c ] && { echo "invalid three times: stopped"; exit 0; }
  done
done
echo "batch done $(date +%T)"
