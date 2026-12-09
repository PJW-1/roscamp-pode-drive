#!/usr/bin/env bash
# 상자 판(2026-12-09): 상자 0.08 x 0.08 x 0.25 m를 줄 위 (1.413, 0.638)에 놓고 치우지 않는다. 칸 box(clean_box_skip: true).
# 사용: run_box.sh <N> [첫 번호]     예: run_box.sh 5      판 이름 box_<번호>, 판 폴더 $RUNS_DIR/box_<번호>
#   RUNS_DIR 기본 /home/ane/gz_runs/simplify1209/box. 그 밖의 환경 변수는 gzrun_lib.sh.
#   gz.lock은 장면(5판 묶음) 단위로, 비고 다른 gz sim이 없을 때 쥐고 판이 끝나면 판정 전에 놓는다(기다리는 동안은 쥐지 않음).
#   판마다 precheck · free -m · GPU · RTF를 wrapper.log에 적는다.
#   끝에서 돈 판을 모두 box_judge.py로 판정해 analysis.jsonl · judge.txt에 남긴다.
# 끝 코드: 0 모두 합격, 1 설정 · precheck 멈춤, 2 사용법, 3 판정 못 한 이름이 있음, 4 불합격 · 판정 못 함 · 무효가 있음.
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
KIND=box
R=${RUNS_DIR:-/home/ane/gz_runs/simplify1209/box}
JUDGE=$HERE/box_judge.py
WATCH=$HERE/board_mover.py
WATCH_LEAD=5
TOPICS="/central/events /pode3/state /pode3/FollowWall/state /pode3/cmd_vel /pode3/sim/truth /pode3/odom \
/pode3/amcl_pose /pode3/scan /pode3/plan /pode3/tf /pode3/tf_static /tf /tf_static"
. "$HERE/gzrun_lib.sh"
mapfile -t LAUNCH_ARGS < <(scenes_py "print('\n'.join(scenes.LAUNCH_ARGS))")

[ $# -ge 1 ] || { echo "usage: run_box.sh <N> [first index]"; exit 2; }
N=$1; FIRST=${2:-1}
case "$N$FIRST" in *[!0-9]*|"") echo "N and first index must be numbers"; exit 2 ;; esac
CELL=box
SCEN=$HERE/$(scenes_py "print(scenes.BOX_SCENARIO)")
[ -f "$SCEN" ] || { echo "no scenario $SCEN"; exit 2; }
prepare || exit 1
if [ -n "$DRY_RUN" ]; then
  dry_params "$CELL" || exit 1
  for i in $(seq "$FIRST" $((FIRST + N - 1))); do dry_name "box_$i" "$CELL" "$SCEN"; done
  dry "after each run: python3 $JUDGE --early <done runs>  (rc 5 -> STOP_box_$CELL, stop)"
  dry "python3 $JUDGE <run folders> --json $R/analysis.jsonl > $R/judge.txt"
  exit 0
fi
# 일찍 멈춤: 같은 항목(B1 · B2 · B3)이 두 판에서 깨지면 남은 판을 돌리지 않는다(STOP_box_<칸>)
early_box() {
  local d dirs=() out rc
  for d in "$R"/box_*; do
    case $d in *.invalid_*|*.fail_*|*.aborted_*) continue ;; esac
    [ -e "$d/DONE" ] && dirs+=("$d")
  done
  [ ${#dirs[@]} -ge 2 ] || return 0
  out=$(python3 "$JUDGE" --early "${dirs[@]}" 2>>"$R/judge.err"); rc=$?
  out=${out##*$'\n'}
  if [ $rc = 5 ]; then
    echo "early stop: $out" > "$R/STOP_box_$CELL"; log "[box] same item failed in two runs: $out -> stop"
    return 1
  fi
  [ $rc = 0 ] || log "[box] early check rc=$rc (judge.err), going on"
  return 0
}
status=0
batch_lock || exit 1
for i in $(seq "$FIRST" $((FIRST + N - 1))); do
  run_name "box_$i" "$CELL" "$SCEN" "box_$CELL"; rc=$?
  [ $rc = 1 ] && exit 1
  [ $rc = 3 ] && status=3
  early_box || break
done
batch_unlock
dirs=()
for d in "$R"/box_*; do
  case $d in *.invalid_*|*.fail_*|*.aborted_*) continue ;; esac
  [ -e "$d/DONE" ] && dirs+=("$d")
done
[ ${#dirs[@]} -gt 0 ] || { log "nothing to judge"; exit $status; }
python3 "$JUDGE" "${dirs[@]}" --json "$R/analysis.jsonl" > "$R/judge.txt" 2> "$R/judge.err"; jrc=$?
cat "$R/judge.txt" >> "$R/wrapper.log"
log "judged ${#dirs[@]} runs rc=$jrc -> $R/judge.txt"
log "== box end $(date -Is)"
[ $jrc != 0 ] && exit $jrc
exit $status
