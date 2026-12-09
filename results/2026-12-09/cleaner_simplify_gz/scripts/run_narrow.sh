#!/usr/bin/env bash
# 좁은 곳 판(2026-12-09): 장면 fleet8(gz_v7, 주문 8건) · p3park(v7_p3_parked.yaml), 칸 main(새 키 끔) · keep(clean_keep_line: true).
# 사용: run_narrow.sh <장면> <칸> <N> [첫 번호]     예: run_narrow.sh fleet8 keep 3     판 이름 <장면>_<칸>_<번호>
#   RUNS_DIR 기본 /home/ane/gz_runs/simplify1209/narrow. 그 밖의 환경 변수는 gzrun_lib.sh.
#   gz.lock은 이 묶음 단위로(run_all_narrow.sh가 부르면 장면 단위로 부모가) 비고 다른 gz sim이 없을 때 쥐고,
#   묶음이 끝나면 판정 전에 놓는다(기다리는 동안은 쥐지 않음). 판마다 precheck · free -m · GPU · RTF를 wrapper.log에 적는다.
#   끝에서 판 폴더의 판을 모두 narrow_judge.py로 판정해 analysis.jsonl · summary.md · judge.txt에 남긴다.
# 끝 코드: 0 모두 합격, 1 설정 · precheck 멈춤, 2 사용법, 3 판정 못 한 이름이 있음, 4 장면 판정이 합격이 아님.
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
KIND=narrow
R=${RUNS_DIR:-/home/ane/gz_runs/simplify1209/narrow}
JUDGE=$HERE/narrow_judge.py
WATCH=$HERE/end_watch.py
WATCH_LEAD=0
TOPICS="/central/events /pode1/state /pode2/state /pode3/state /pode1/sim/truth /pode2/sim/truth \
/pode3/sim/truth /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel /pode3/odom"
. "$HERE/gzrun_lib.sh"
mapfile -t LAUNCH_ARGS < <(scenes_py "print('\n'.join(scenes.LAUNCH_ARGS))")

# 판 폴더의 판을 모두 판정한다(run_all_narrow.sh도 부른다)
judge_all() {
  local d sc dirs=() jrc tried=""
  for d in "$R"/fleet8_* "$R"/p3park_*; do
    [ -e "$d" ] || continue
    # 돌려 본 장면은 유효 판이 없어도 판정한다(판정 못 함)
    sc=$(basename "$d" | cut -d_ -f1)
    case ",$tried," in *",$sc,"*) ;; *) tried="$tried,$sc" ;; esac
    case $d in *.invalid_*|*.fail_*|*.aborted_*) continue ;; esac
    [ -e "$d/DONE" ] && dirs+=("$d")
  done
  [ -n "$tried" ] || { log "nothing to judge"; return 0; }
  [ ${#dirs[@]} -gt 0 ] || { log "no valid run in ${tried#,}: undetermined"; return 3; }
  python3 "$JUDGE" "${dirs[@]}" --scenes "${tried#,}" --json "$R/analysis.jsonl" --summary "$R/summary.md" \
    > "$R/judge.txt" 2> "$R/judge.err"
  jrc=$?
  cat "$R/judge.txt" >> "$R/wrapper.log"
  log "judged ${#dirs[@]} runs rc=$jrc -> $R/summary.md"
  return $jrc
}
[ -z "${RUN_NARROW_LIB:-}" ] || return 0

[ $# -ge 3 ] || { echo "usage: run_narrow.sh <scene> <cell> <N> [first index]"; exit 2; }
SCENE=$1; CELL=$2; N=$3; FIRST=${4:-1}
case "$N$FIRST" in *[!0-9]*|"") echo "N and first index must be numbers"; exit 2 ;; esac
read -r SCEN LOCAL < <(scenes_py "s = scenes.SCENES['$SCENE']; scenes.cell_params('narrow', '$CELL')
print(s.scenario, 'true' if s.local_file else 'false')" 2>/dev/null) \
  || { echo "bad scene or cell: $SCENE $CELL"; exit 2; }
[ "$LOCAL" = true ] && SCEN=$HERE/$SCEN
prepare || exit 1
if [ -n "$DRY_RUN" ]; then
  dry_params "$CELL" || exit 1
  for i in $(seq "$FIRST" $((FIRST + N - 1))); do dry_name "${SCENE}_${CELL}_$i" "$CELL" "$SCEN"; done
  [ "$CELL" = keep ] && dry "after each keep run: python3 $JUDGE --early <done ${SCENE}_keep runs>  (rc 5 -> STOP_${SCENE}_keep, stop)"
  dry "python3 $JUDGE <run folders> --json $R/analysis.jsonl --summary $R/summary.md > $R/judge.txt"
  exit 0
fi
# 일찍 멈춤: 같은 항목(N1 · N2)이 이 장면 keep 두 판에서 깨지면 남은 keep 판을 돌리지 않는다(STOP_<장면>_keep)
early_narrow() {
  local d dirs=() out rc
  for d in "$R/${SCENE}_keep_"*; do
    case $d in *.invalid_*|*.fail_*|*.aborted_*) continue ;; esac
    [ -e "$d/DONE" ] && dirs+=("$d")
  done
  [ ${#dirs[@]} -ge 2 ] || return 0
  out=$(python3 "$JUDGE" --early "${dirs[@]}" 2>>"$R/judge.err"); rc=$?
  out=${out##*$'\n'}
  if [ $rc = 5 ]; then
    echo "early stop: $out" > "$R/STOP_${SCENE}_keep"; log "[$SCENE] same item failed in two keep runs: $out -> stop"
    return 1
  fi
  [ $rc = 0 ] || log "[$SCENE] early check rc=$rc (judge.err), going on"
  return 0
}
status=0
batch_lock || exit 1
for i in $(seq "$FIRST" $((FIRST + N - 1))); do
  run_name "${SCENE}_${CELL}_$i" "$CELL" "$SCEN" "${SCENE}_$CELL"; rc=$?
  [ $rc = 1 ] && exit 1
  [ $rc = 3 ] && status=3
  if [ "$CELL" = keep ]; then early_narrow || break; fi
done
batch_unlock
[ -n "${NO_JUDGE:-}" ] && exit $status
judge_all; jrc=$?
log "== narrow $SCENE $CELL end $(date -Is)"
[ $jrc != 0 ] && exit $jrc
exit $status
