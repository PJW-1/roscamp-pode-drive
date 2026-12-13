#!/bin/bash
# 묶음이 끝난 뒤, 판 도구 커밋 $1(마지막 판정 도구)로 모든 판을 정식 판정한다. 끝 코드는 ad_judge.py final과 같다
# (0 합격, 4 불합격, 3 판정 못 함), 1 설정 문제. 판 폴더는 고치지 않는다.
#   MSYS_NO_PATHCONV=1 wsl -e bash .../rejudge.sh <커밋> [ROOT]
# 판 중 판정이 판정 못 함이 된 까닭 둘을 여기서 푼다(판 · 기준은 그대로):
#  - kit 안 h4_judge.py 사본은 저장소 뿌리를 자기 깊이로 세어 analyze_h4를 못 찾는다(창 2 r6pk0 판과 같은 일).
#    창 2 rejudge_h4.sh처럼, 빌드 소스(release 트리)의 같은 판정기(kit 사본과 바이트까지 같음을 확인)를 쓴다.
#  - 칸 가드가 판 끝에 "묶음 밖 프로세스" 명령 줄을 바이트로 잘라 run_meta.txt에 적어, 한글이 잘리면 UTF-8로 못 읽는다.
#    판마다 그림자 폴더(ROOT/rejudge_<커밋>/h4/<판>)를 만들어 원본 파일을 symlink로 걸고, run_meta.txt만 깨진 바이트를
#    U+FFFD로 바꾼 사본을 둔다(바꾼 바이트 수를 기록). 판정 파일(judge_one · dock · aisle_stand)은 그림자 폴더에 새로 쓴다.
T=${1:?usage: rejudge.sh <tools commit> [ROOT]}
R=${2:-$HOME/gz_runs/aisle1213}
G=/mnt/c/Users/pjw/ros2camp/pode-drive
S=$HOME/gg_build/rs1210/aisle1213/src
BUILD_DIR=$S/install
W6_ENV=/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
DOMAIN=88
T=$(git -C "$G" rev-parse --verify "$T^{commit}") || exit 1
[ -d "$R/h4" ] || { echo "no $R/h4"; exit 1; }
grep -q "aisle1213 end" "$R/run_ad.log" 2>/dev/null || { echo "the batch has not ended (no 'aisle1213 end' in run_ad.log): stop"; exit 1; }
KIT=$HOME/gg_build/rs1210/aisle1213/kit
HJ=$S/results/2026-12-11/narrow_gap_costmap/scripts/h4/h4_judge.py
cmp -s "$HJ" "$KIT/results/2026-12-12/release_demo_1214/b2140/ngc/h4/h4_judge.py" \
  || { echo "release tree h4_judge.py differs from the kit copy: stop"; exit 1; }
J=$KIT/results/2026-12-12/release_demo_1214/scripts/rel_gz_judge.py
DOCK=$KIT/results/2026-12-11/team_dev_sync/g4/dock_check.py
X=$HOME/gg_build/rs1210/aisle1213/tools_${T:0:12}
rm -rf "$X"; mkdir -p "$X"
git -C "$G" archive "$T" results/2026-12-13/clean_aisle_defer | tar -x -C "$X" || exit 1
K=$X/results/2026-12-13/clean_aisle_defer
O=$R/rejudge_${T:0:12}
rm -rf "$O"; mkdir -p "$O/h4"
{ echo "tools $T"; echo "h4_judge $HJ (same bytes as the kit copy)"; } > "$O/rejudge_meta.txt"
cd /tmp || exit 1
for raw0 in "$R"/off_run*.raw.json "$R"/on_run*.raw.json; do
  [ -e "$raw0" ] || continue
  name=$(basename "$raw0" .raw.json); mode=${name%%_run*}; i=${name##*_run}
  d=$R/h4/${i}_$mode; sh=$O/h4/${i}_$mode
  [ -d "$d" ] || { echo "$name: no run folder $d" | tee -a "$O/rejudge_meta.txt"; continue; }
  mkdir -p "$sh"
  for f in "$d"/*; do
    case $(basename "$f") in run_meta.txt|judge_one.jsonl|judge_one.err|dock.json|dock.txt|aisle_stand.json|aisle_stand.txt) continue ;; esac
    ln -s "$f" "$sh/$(basename "$f")"
  done
  python3 - "$d/run_meta.txt" "$sh/run_meta.txt" <<'PY' | tee -a "$O/rejudge_meta.txt"
import sys
b = open(sys.argv[1], "rb").read()
t = b.decode("utf-8", "replace")
open(sys.argv[2], "w", encoding="utf-8", newline="").write(t)
print(f"{sys.argv[1]}: {t.count(chr(0xFFFD)) - b.decode('utf-8', 'ignore').count(chr(0xFFFD))} bad byte runs replaced")
PY
  ( source "$W6_ENV" >/dev/null 2>&1 && source "$BUILD_DIR/local_setup.bash" >/dev/null 2>&1 \
    && nice -n 10 python3 "$HJ" "$sh" ) > "$sh/judge_one.jsonl" 2> "$sh/judge_one.err"
  echo "$name h4_judge rc=$?" | tee -a "$O/rejudge_meta.txt"
  python3 "$DOCK" "$sh" --json "$sh/dock.json" > "$sh/dock.txt" 2>&1; echo "$name dock rc=$?" >> "$O/rejudge_meta.txt"
  j=$(python3 "$J" run h4 "$sh" "$DOMAIN") || { echo "$name rel_gz_judge error: $j" | tee -a "$O/rejudge_meta.txt"; continue; }
  echo "$j" > "$O/$name.raw.json"
  nice -n 10 python3 "$K/aisle_stand.py" "$sh" --tree "$S" --json "$sh/aisle_stand.json" > "$sh/aisle_stand.txt" 2>&1
  echo "$name stand rc=$? $(grep -E '^max_stand' "$sh/aisle_stand.txt")" | tee -a "$O/rejudge_meta.txt"
  python3 "$K/gz/ad_judge.py" run "$mode" "$O/$name.raw.json" "$sh/aisle_stand.json" "$sh" > "$O/$name.json" \
    || { echo "$name ad_judge error" | tee -a "$O/rejudge_meta.txt"; rm -f "$O/$name.json"; continue; }
  python3 -c "import json,sys; j=json.load(open(sys.argv[1])); print(sys.argv[2], j['verdict'], j['reasons'], j['undetermined'])" \
    "$O/$name.json" "$name" | tee -a "$O/rejudge_meta.txt"
done
python3 "$K/gz/ad_judge.py" final "$O" --json "$O/ad_verdict.json" | tee -a "$O/rejudge_meta.txt"
exit "${PIPESTATUS[0]}"
