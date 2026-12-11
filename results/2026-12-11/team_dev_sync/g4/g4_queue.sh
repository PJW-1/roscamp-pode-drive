#!/usr/bin/env bash
# 팀 dev G4 Gazebo(0.6절): 운반 왕복 3판 → H4 3판을 판 하나씩 돌고, 판마다 판정 · 도크 확인 · 시간 문턱을 본다.
# 사용(WSL, 칸은 바깥에서 쥔다. 칸 2면 HEAVY_LOCK도 그 파일로):
#   flock -n ~/ros2camp/.heavy_run.lock2 env HEAVY_LOCK=$HOME/ros2camp/.heavy_run.lock2 HEAVY_LOCK_HELD=1 \
#     BUILD_DIR=~/gg_build/s1211/g4/src/install NGC=~/gg_build/s1211/g4/src/results/2026-12-11/narrow_gap_costmap/scripts \
#     R=~/gz_runs/s1211g4 bash g4_queue.sh
# 끝 코드: 0 다 돌았음(판정은 R/g4_verdict.json), 1 설정 문제로 시작 못 함, 4 같은 까닭 실패 두 번으로 멈춤, 3 판정 불가로 멈춤
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
D=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
: "${NGC:?NGC (창 3 회귀 도구 scripts 폴더) 필요}" "${BUILD_DIR:?}" "${R:?}"
# shellcheck disable=SC1091
. "$NGC/common.sh"
export G4_DOMAIN=86 H4_DOMAIN=87 BUILD_DIR R HEAVY_LOCK HEAVY_LOCK_HELD
mkdir -p "$R"; LOG=$R/g4_queue.log
heavy_check || exit 1
need_build || exit 1
# 고친 실행기여야 한다: 도메인을 환경 변수로 받지 않으면 창 3의 76 · 77과 겹치므로 시작하지 않는다
grep -q 'G4_DOMAIN' "$NGC/g4/run_g4.sh" && grep -q 'H4_DOMAIN' "$NGC/h4/run_h4.sh" \
  || { say "runner does not take G4_DOMAIN/H4_DOMAIN: not the fixed runner, stop"; exit 1; }
say "g4 queue start build=$BUILD_DIR runs=$R ngc=$NGC code=$(git -C "$(dirname "$BUILD_DIR")" rev-parse HEAD 2>/dev/null)"

reasons() {  # $1 판정 JSON(한 줄 · 파일) → 실패 항목 이름을 정렬해 한 줄로
  python3 - "$@" <<'PY'
import json, sys
bad = []
for a in sys.argv[1:]:
    try:
        txt = open(a, encoding="utf-8").read().strip().splitlines()
    except OSError:
        bad.append(f"missing:{a.rsplit('/', 1)[-1]}"); continue
    for line in txt if a.endswith(".jsonl") else ["\n".join(txt)]:  # h4: 판 줄(시간) + 종합 줄(항목)
        j = json.loads(line)
        for k, v in (j.get("items") or {}).items():
            if v is False: bad.append(k)
        if j.get("verdict") in ("INVALID", "UNDETERMINED"): bad.append("undetermined")
        for k, lim in (("duration_s", 235.8), ("cleaner_o_in_s", 95.8)):
            v = j.get(k, (j.get("record") or {}).get("orders", {}).get(k) if k == "duration_s" else None)
            if v is not None and v > lim: bad.append(f"{k}>{lim}")
print(";".join(sorted(set(bad))))
PY
}

scene() {  # $1 g4|h4
  local s=$1 prev="" i why rc dir
  for i in 1 2 3; do
    if [ "$s" = g4 ]; then bash "$NGC/g4/run_g4.sh" 1 "$i"; rc=$?; dir=$R/g4/run$i
    else bash "$NGC/h4/run_h4.sh" 1 "$i"; rc=$?; dir=$R/h4/${i}_on
      [ -d "$dir" ] && python3 "$NGC/h4/h4_judge.py" "$dir" > "$dir/judge_one.jsonl" 2>> "$LOG"
    fi
    say "$s run $i rc=$rc"
    case $rc in 1|130) say "$s run $i could not run (rc=$rc): stop"; return 1 ;; esac
    python3 "$D/dock_check.py" "$dir" --json "$dir/dock.json" > "$dir/dock.txt" 2>&1
    if [ "$s" = g4 ]; then why=$(reasons "$dir/verdict.json" "$dir/dock.json")
    else why=$(reasons "$dir/judge_one.jsonl" "$dir/dock.json"); fi
    say "$s run $i fail reasons: '${why}'"
    if [ -n "$why" ] && [ "$why" = "$prev" ]; then say "$s: same failure twice ($why): stop"; return 4; fi
    [ -n "$why" ] && prev=$why
    [ "$rc" = 4 ] && { say "$s runner stopped the scene (two failed runs)"; return 4; }
    [ "$rc" = 3 ] && { say "$s run $i undetermined (invalid 3 times): stop"; return 3; }
  done
  return 0
}

st=0
for s in g4 h4; do
  scene "$s"; st=$?
  python3 "$NGC/regress.py" "$R" --scene "$s" --json "$R/regress_$s.json" >> "$LOG" 2>&1; say "$s regress rc=$?"
  [ "$st" = 0 ] || break
done
python3 "$NGC/h4/h4_judge.py" "$R"/h4/*_on --json "$R/h4_judge_all.jsonl" > "$R/h4_judge_all.txt" 2>&1
say "g4 queue end status=$st"
exit $st
