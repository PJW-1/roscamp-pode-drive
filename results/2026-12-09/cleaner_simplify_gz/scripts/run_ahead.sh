#!/usr/bin/env bash
# 앞길 정지 판(2026-12-09 저녁, 기준 문서 4절): 칸 boxa · lapa · lapm을 정한 차례로 한 묶음(gz.lock 한 번)에 돈다.
# 사용: run_ahead.sh            판 폴더 $RUNS_DIR/<칸>_<번호>(기본 /home/ane/gz_runs/simplify1209/ahead)
#   차례: boxa 1~5, 그다음 lapa · lapm을 엇갈려(lapa_1 lapm_1 lapm_2 lapa_2 lapa_3 lapm_3 lapa_4 lapa_5).
#   AHEAD_ORDER(판 이름을 빈칸으로)와 AHEAD_GROUPS(판정 종합, 쉼표로)로 다른 묶음을 돈다(1단계: run_stage1.sh).
#   AHEAD_EXTRA_DIRS(판 폴더를 빈칸으로)는 끝 판정에만 더한다(다른 묶음에서 돈 lapm을 다시 쓸 때).
#   그 밖의 환경 변수는 gzrun_lib.sh(DRY_RUN=1이면 할 일만 찍는다).
#   판마다 끝나면 같은 칸의 끝난 판을 ahead_judge.py --early로 보고, 같은 항목이 두 판 깨졌거나
#   일찍 멈춤 판정 자체가 두 번 오류면 그 칸을 멈춘다.
#   끝에서 돈 판을 모두 ahead_judge.py --full로 판정해 analysis.jsonl · judge.txt에 남긴다(빠진 종합은 판정 못 함).
# 끝 코드: 0 모두 합격, 1 설정 · precheck 멈춤, 3 판정 못 함(판이 없음 포함), 4 불합격.
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
KIND=box
R=${RUNS_DIR:-/home/ane/gz_runs/simplify1209/ahead}
JUDGE=$HERE/ahead_judge.py
WATCH=$HERE/board_mover.py
WATCH_LEAD=5
TOPICS="/central/events /pode3/state /pode3/FollowWall/state /pode3/cmd_vel /pode3/sim/truth /pode3/odom \
/pode3/amcl_pose /pode3/scan /pode3/plan /pode3/tf /pode3/tf_static /tf /tf_static \
/pode3/local_costmap/costmap /pode3/local_costmap/costmap_updates"
if [ -n "${AHEAD_ORDER:-}" ]; then
  read -r -a ORDER <<< "$AHEAD_ORDER"
else
  ORDER=(boxa_1 boxa_2 boxa_3 boxa_4 boxa_5 lapa_1 lapm_1 lapm_2 lapa_2 lapa_3 lapm_3 lapa_4 lapa_5)
fi
GROUPS_ARG=${AHEAD_GROUPS:-G-A,G-L}
. "$HERE/gzrun_lib.sh"
SCEN=$HERE/$(scenes_py "print(scenes.BOX_SCENARIO)")
[ -f "$SCEN" ] || { echo "no scenario $SCEN"; exit 2; }
mkdir -p "$R" 2>/dev/null
prepare || exit 1
cell_of() { echo "${1%_*}"; }
CELLS=()  # 차례에 나오는 칸(처음 나온 차례)
for n in "${ORDER[@]}"; do
  c=$(cell_of "$n"); case " ${CELLS[*]} " in *" $c "*) ;; *) CELLS+=("$c") ;; esac
done
set_launch() { mapfile -t LAUNCH_ARGS < <(scenes_py "print('\n'.join(scenes.launch_args('$1')))"); }
done_dirs() {  # $1 칸: 끝 표시가 있는 그 칸 판 폴더들
  local d
  for d in "$R"/"$1"_*; do
    case $d in *.invalid_*|*.fail_*|*.aborted_*) continue ;; esac
    [ -e "$d/DONE" ] && echo "$d"
  done
}
if [ -n "$DRY_RUN" ]; then
  for c in "${CELLS[@]}"; do dry_params "$c" || exit 1; done
  for n in "${ORDER[@]}"; do set_launch "$(cell_of "$n")"; dry_name "$n" "$(cell_of "$n")" "$SCEN"; done
  dry "after each run: python3 $JUDGE --early <done runs of that cell>  (rc 5 -> STOP_ahead_<cell>)"
  dry "python3 $JUDGE <run folders> ${AHEAD_EXTRA_DIRS:-} --full --groups $GROUPS_ARG --json $R/analysis.jsonl > $R/judge.txt"
  for d in ${AHEAD_EXTRA_DIRS:-}; do [ -f "$d/DONE" ] || { echo "extra run $d is not done"; exit 3; }; done
  exit 0
fi
early_cell() {  # $1 칸. 끝난 판 목록이 지난번과 같으면 다시 보지 않는다(오류는 판 목록마다 한 번만 센다)
  local dirs out rc key
  mapfile -t dirs < <(done_dirs "$1")
  [ ${#dirs[@]} -ge 2 ] || return 0
  key=$(printf '%s ' "${dirs[@]##*/}")
  [ "$key" = "$(cat "$R/early_last_$1" 2>/dev/null)" ] && return 0
  echo "$key" > "$R/early_last_$1"
  out=$(python3 "$JUDGE" --early "${dirs[@]}" 2>>"$R/judge.err"); rc=$?
  out=${out##*$'\n'}
  if [ $rc = 5 ]; then
    echo "early stop: $out" > "$R/STOP_ahead_$1"; log "[ahead] $1: same item failed in two runs: $out -> stop"
  elif [ $rc != 0 ]; then
    echo "$(date -Is) rc=$rc runs: $key" >> "$R/early_err_$1"
    if [ "$(wc -l < "$R/early_err_$1")" -ge 2 ]; then
      echo "early check failed twice (rc=$rc, judge.err)" > "$R/STOP_ahead_$1"
      log "[ahead] $1: early check failed twice (rc=$rc) -> stop"
    else
      log "[ahead] $1 early check rc=$rc (judge.err), going on once"
    fi
  fi
  return 0
}
status=0
rm -f "$R"/early_last_* "$R"/early_err_*  # 일찍 멈춤 판정 오류는 이번 실행 안에서만 센다
batch_lock || exit 1
log "== ahead start $(date -Is) order ${ORDER[*]}"
for n in "${ORDER[@]}"; do
  c=$(cell_of "$n")
  set_launch "$c"
  run_name "$n" "$c" "$SCEN" "ahead_$c"; rc=$?
  [ $rc = 1 ] && exit 1
  [ $rc = 3 ] && status=3
  early_cell "$c"
done
batch_unlock
dirs=()
for c in "${CELLS[@]}"; do mapfile -t -O "${#dirs[@]}" dirs < <(done_dirs "$c"); done
for d in ${AHEAD_EXTRA_DIRS:-}; do
  [ -f "$d/DONE" ] || { log "extra run $d is not done"; exit 3; }
  dirs+=("$d")
done
[ ${#dirs[@]} -gt 0 ] || { log "nothing to judge"; exit 3; }
python3 "$JUDGE" "${dirs[@]}" --full --groups "$GROUPS_ARG" --json "$R/analysis.jsonl" > "$R/judge.txt" 2> "$R/judge.err"; jrc=$?
cat "$R/judge.txt" >> "$R/wrapper.log"
log "judged ${#dirs[@]} runs rc=$jrc -> $R/judge.txt"
log "== ahead end $(date -Is)"
[ $jrc != 0 ] && exit $jrc
exit $status
