#!/usr/bin/env bash
# 헤드리스 판(기준: docs/cleaner_simplify_criteria_2026-12-09.md 1절). 저장소 뿌리에서 돈다.
#   bash results/2026-12-09/cleaner_simplify/scripts/run_headless.sh [jobs]
# 일찍 멈춤: 판 도구가 예외로 끝나면 그 자리에서 멈추고 run.log에 적는다(기준은 같은 까닭 두 번,
# 이 스크립트는 한 번에 멈춘다). H-A keep은 seed 1~10을 먼저 돌려 KA1이 깨지면 11~40을 돌리지 않는다.
set -eo pipefail
JOBS="${1:-4}"
ROOT="$(git rev-parse --show-toplevel)"
OUT="${OUT:-$ROOT/results/2026-12-09/cleaner_simplify}"  # 결과 폴더(두 번째 판은 cleaner_simplify_r2)
S="$ROOT/results/2026-12-09/cleaner_simplify/scripts"
mkdir -p "$OUT"
set +u
source /opt/ros/jazzy/setup.bash
source /home/ane/ros2camp/academy_1207_pm/simenv.sh 62
set -u
cd "$ROOT"
LOG="$OUT/run.log"
echo "code $(git rev-parse --short HEAD), jobs $JOBS, $(date '+%F %T')" | tee "$LOG"
trap 'echo "== 멈춤: 판 도구 예외(줄 $LINENO, $(date +%T)). 위 출력을 보라" | tee -a "$LOG"' ERR
sweep() {  # 칸 이름, seed 범위, 더할 파라미터...
  local name="$1" seeds="$2"; shift 2
  local sets=()
  for kv in "$@"; do sets+=(--set "$kv"); done
  echo "== $name seeds $seeds $* $(date +%T)" | tee -a "$LOG"
  python3 tools/cleaner_defer_sweep.py -c default d2_default --seeds $(seq $seeds) --jobs "$JOBS" \
    "${sets[@]}" --json "$OUT/$name.json" --md "$OUT/$name.md" >/dev/null
}
judge() {  # 판정 이름, 나머지는 headless_judge.py 인자
  local name="$1"; shift
  set +e
  python3 "$S/headless_judge.py" "$@" --md "$OUT/judge_$name.md" >/dev/null
  local rc=$?
  set -e
  echo "$name rc=$rc" | tee -a "$LOG"
  return $rc
}
sweep main "1 40"
sweep keep_a "1 10" clean_keep_line=true
rc=0
judge keep_early keep --early "$OUT/main.json" "$OUT/keep_a.json" || rc=$?
case $rc in
  0)
    sweep keep_b "11 40" clean_keep_line=true
    judge keep keep "$OUT/main.json" "$OUT/keep_a.json" "$OUT/keep_b.json" || true ;;
  4) echo "== H-A 일찍 멈춤: KA1이 seed 1~10에서 깨짐, keep 11~40 안 돌림 → 불합격" | tee -a "$LOG" ;;
  *) echo "== 멈춤: 일찍 멈춤 판정이 입력 오류 · 예외(rc=$rc)로 끝남, 판정하지 않음" | tee -a "$LOG"
     exit 2 ;;
esac
sweep box "1 20" clean_box_skip=true
judge box box "$OUT/main.json" "$OUT/box.json" || true
echo "== 끝 $(date +%T)" | tee -a "$LOG"
