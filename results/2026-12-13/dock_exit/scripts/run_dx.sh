#!/usr/bin/env bash
# dock_exit_replan Gazebo 확인(사용자 12-13 16:05 지시 3): r5def 장면(R5 운반 왕복, 시뮬 기본 dock_front 켬)을 스위치 켜고 2판.
#   MSYS_NO_PATHCONV=1 wsl -e bash <이 스크립트> <커밋>    (칸 1을 스스로 잡는다. 차 있으면 75로 끝난다)
# 키트 b2140/run_b.sh의 r5def 몫을 본떴다. 바꾼 것: 변형은 r5dx 하나(run_g4_dx.sh, G4_DOCK_EXIT=true),
# 판정은 rel_gz_judge.py run g4(judge_gz 여섯 항목 + dock D1 ~ D3, b_judge.py r5def와 같음) + dx_judge.py(고정 길로 나감).
# 끝 코드: 0 두 판 모두 합격, 4 불합격 있음, 3 판정 불가 있음, 1 설정 문제 · 멈춤, 75 칸이 차 있음
REL=$1
[ -n "$REL" ] || { echo "usage: run_dx.sh <commit>"; exit 1; }
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
KIT=/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214
L=$HOME/ros2camp/.heavy_run.lock
ROOT=${ROOT:-$HOME/gz_runs/r1214/dx1213}
BUILD_DIR=${BUILD_DIR:-$HOME/gg_build/r1214/release/src/install}
SRC=$(cd "$BUILD_DIR/.." && pwd) || exit 1
J=$KIT/scripts/rel_gz_judge.py
DOCK=/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-11/team_dev_sync/g4/dock_check.py
[ -e "$ROOT" ] && { echo "ROOT=$ROOT already exists: use a new ROOT"; exit 1; }
head=$(git -C "$SRC" rev-parse HEAD) || exit 1
[ "$head" = "$(git -C "$SRC" rev-parse "$REL^{commit}" 2>/dev/null)" ] || { echo "build source HEAD $head is not REL $REL"; exit 1; }
[ "$(cat "$BUILD_DIR/.built_head" 2>/dev/null)" = "$head" ] || { echo "build $BUILD_DIR was not made from source HEAD"; exit 1; }
grep -q '^dock_exit_replan: false' "$BUILD_DIR/fleet_core/lib/python3.12/site-packages/fleet_core/data/fleet_params.yaml" 2>/dev/null \
  || ls "$BUILD_DIR"/fleet_core/lib/python3*/site-packages/fleet_core/data/fleet_params.yaml > /dev/null || { echo "no installed fleet_params.yaml"; exit 1; }
for f in "$J" "$DOCK" "$S/run_g4_dx.sh" "$S/dx_judge.py"; do [ -f "$f" ] || { echo "no $f"; exit 1; }; done
exec 9>>"$L"
flock -n 9 || { echo "$(date '+%F %T') slot 1 busy: not started"; exit 75; }
mkdir -p "$ROOT"
LOG=$ROOT/run_dx.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
say "slot 1 taken by pid $$ (dx1213) REL=$head build=$BUILD_DIR"
echo "$head" > "$ROOT/rel_commit.txt"
export HEAVY_LOCK=$L HEAVY_LOCK_HELD=1 BUILD_DIR G4_DOMAIN=86
export GZ_CHAIN=dx1213_$$ GZ_GUARD_DIR=$ROOT/guard

run_one() {  # $1 번호. 0 판정함, 1 돌 수 없음, 3 판정 도구 오류
  local i=$1 R=$ROOT/r5dx dir rc j x
  dir=$R/g4/run$i
  R=$R G4_DOCK_EXIT=true bash "$S/run_g4_dx.sh" 1 "$i"; rc=$?
  case $rc in 0|3|4) ;; *) say "r5dx run $i could not run (rc=$rc)"; return 1 ;; esac
  say "r5dx run $i runner rc=$rc"
  if [ -d "$dir" ]; then
    rm -f "$dir/dock.json"
    python3 "$DOCK" "$dir" --json "$dir/dock.json" > "$dir/dock.txt" 2>&1; say "r5dx run $i dock rc=$?"
  fi
  j=$(python3 "$J" run g4 "$dir" 86) || { say "r5dx run $i rel_gz_judge error: $j"; return 3; }
  x=$(python3 "$S/dx_judge.py" "$dir") || { say "r5dx run $i dx_judge error: $x"; return 3; }
  python3 - "$j" "$x" > "$ROOT/r5dx_run$i.json" <<'PY'
import json, sys
a, b = json.loads(sys.argv[1]), json.loads(sys.argv[2])
out = {"reasons": list(a.get("reasons") or []) + list(b.get("reasons") or []),
       "undetermined": a.get("undetermined") or b.get("undetermined"),
       "record": {"gz": a.get("record"), "dx": b.get("record")}}
out["verdict"] = "UNDETERMINED" if out["undetermined"] else ("FAIL" if out["reasons"] else "PASS")
print(json.dumps(out, ensure_ascii=False))
PY
  say "r5dx run $i judged: $(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(d["verdict"], d["reasons"], "dx_fail", len(d["record"]["dx"]["dock_exit_plan_fail"]), "fixed_exit_marked", d["record"]["dx"]["fixed_exit_marked"])' "$ROOT/r5dx_run$i.json")"
  return 0
}

for i in 1 2; do
  run_one "$i"; rc=$?
  if [ "$rc" = 1 ]; then
    say "r5dx run $i: start once more (could not run)"
    run_one "$i"; rc=$?
    [ "$rc" = 1 ] && { say "r5dx run $i could not run twice: stop"; exit 1; }
  fi
  [ "$rc" = 3 ] && say "r5dx run $i: judge tool error, recorded as missing"
done
fin=$(python3 - "$ROOT" <<'PY'
import json, sys
from pathlib import Path
vs = []
for i in (1, 2):
    p = Path(sys.argv[1]) / f"r5dx_run{i}.json"
    vs.append(json.loads(p.read_text())["verdict"] if p.is_file() else "MISSING")
print(0 if vs == ["PASS", "PASS"] else 4 if "FAIL" in vs else 3, *vs)
PY
)
say "dx1213 end: $fin (0 두 판 합격, 4 불합격 있음, 3 그 밖); slot 1 released"
exit "${fin%% *}"
