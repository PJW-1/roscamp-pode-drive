#!/usr/bin/env bash
# 끝난 r5dx 판을 Gazebo 없이 다시 판정한다(dx_judge.py를 고친 뒤, Codex 12-13 지적). run_dx.sh의 판정 몫과 같은 합치기.
#   MSYS_NO_PATHCONV=1 wsl -e bash <이 스크립트> [ROOT]   (기본 ~/gz_runs/r1214/dx1213) → r5dx_run<i>.rejudge.json, 원래 판정 파일은 두고
# 끝 코드: 0 두 판 모두 합격, 4 불합격 있음, 3 그 밖
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
ROOT=${1:-$HOME/gz_runs/r1214/dx1213}
J=/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts/rel_gz_judge.py
vs=()
for i in 1 2; do
  dir=$ROOT/r5dx/g4/run$i
  [ -d "$dir" ] || { vs+=(MISSING); continue; }
  j=$(python3 "$J" run g4 "$dir" 86) || { echo "run$i rel_gz_judge error: $j"; vs+=(ERROR); continue; }
  x=$(python3 "$S/dx_judge.py" "$dir") || { echo "run$i dx_judge error: $x"; vs+=(ERROR); continue; }
  python3 - "$j" "$x" > "$ROOT/r5dx_run$i.rejudge.json" <<'PY'
import json, sys
a, b = json.loads(sys.argv[1]), json.loads(sys.argv[2])
out = {"reasons": list(a.get("reasons") or []) + list(b.get("reasons") or []),
       "undetermined": a.get("undetermined") or b.get("undetermined"),
       "record": {"gz": a.get("record"), "dx": b.get("record")}}
out["verdict"] = "UNDETERMINED" if out["undetermined"] else ("FAIL" if out["reasons"] else "PASS")
print(json.dumps(out, ensure_ascii=False))
PY
  v=$(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(d["verdict"]); print(" reasons", d["reasons"], "end", d["record"]["dx"].get("end"), "dx_fail", len(d["record"]["dx"]["dock_exit_plan_fail"]), file=sys.stderr)' "$ROOT/r5dx_run$i.rejudge.json")
  echo "run$i rejudged: $v"; vs+=("$v")
done
if [ "${vs[*]}" = "PASS PASS" ]; then echo "rejudge: 0 ${vs[*]}"; exit 0; fi
case " ${vs[*]} " in *" FAIL "*) echo "rejudge: 4 ${vs[*]}"; exit 4 ;; esac
echo "rejudge: 3 ${vs[*]}"; exit 3
