#!/usr/bin/env bash
# 팀 dev G4 Gazebo(0.6절): 운반 왕복 3판 → H4 3판을 판 하나씩 돌고, 판마다 판정 · 도크 확인 · 시간 문턱 · 도메인을 본다.
# 사용(WSL, 칸은 바깥에서 쥔다):
#   flock -n ~/ros2camp/.heavy_run.lock2 env HEAVY_LOCK=$HOME/ros2camp/.heavy_run.lock2 HEAVY_LOCK_HELD=1 \
#     BUILD_DIR=~/gg_build/s1211/g4/src/install R=~/gz_runs/s1211g4 REQUIRE="<커밋> ..." bash g4_queue.sh
# 창 3 도구(NGC)는 늘 BUILD_DIR 옆 소스 트리 안의 results/2026-12-11/narrow_gap_costmap/scripts를 쓴다(다른 트리 지정 없음).
# R은 새 폴더여야 한다(옛 판정 파일 · DONE을 다시 읽지 않게).
# 끝 코드: 0 G4 지킴, 4 못 지킴(같은 까닭 두 번으로 멈춘 경우 포함), 3 판정 불가, 1 설정 문제로 시작 못 함
# SCENES: 돌 장면(기본 "g4 h4", 12-12 팀 dev H4 3판은 "h4"). TIME_NO_STOP=1: 시간 항목(time:*, h4:cleaner_o_in_sum_le_274.5)은
#   판마다 판정 · 기록하지만 "같은 까닭 두 번" 멈춤 셈에서 뺀다(12-12 02:5x 사용자 결정, 기록 문서 0.7절). 기능 · 안전 항목은 그대로 센다.
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
D=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
: "${BUILD_DIR:?}" "${R:?}" "${REQUIRE:?set REQUIRE to the 0.6 criteria commit}"
SRC=$(cd "$BUILD_DIR/.." && pwd)
NGC=$SRC/results/2026-12-11/narrow_gap_costmap/scripts
# shellcheck disable=SC1091
. "$NGC/common.sh" || exit 1
export G4_DOMAIN=86 H4_DOMAIN=87 BUILD_DIR R HEAVY_LOCK HEAVY_LOCK_HELD
[ -e "$R/g4" ] || [ -e "$R/h4" ] && { echo "R=$R already has g4/ or h4/: use a new R"; exit 1; }
SCENES=${SCENES:-g4 h4}
case " $SCENES " in " g4 h4 "|" g4 "|" h4 ") ;; *) echo "SCENES='$SCENES' must be 'g4 h4', 'g4' or 'h4'"; exit 1 ;; esac
case ${TIME_NO_STOP:-0} in 0|1) ;; *) echo "TIME_NO_STOP must be 0 or 1"; exit 1 ;; esac
mkdir -p "$R"; LOG=$R/g4_queue.log
case $(readlink -f "$HEAVY_LOCK") in
  "$(readlink -f "$HOME/ros2camp/.heavy_run.lock")"|"$(readlink -f "$HOME/ros2camp/.heavy_run.lock2")") ;;
  *) say "HEAVY_LOCK $HEAVY_LOCK is not one of the two Gazebo slots: stop"; exit 1 ;;
esac
heavy_check || exit 1
need_build || exit 1
[ "$(cat "$BUILD_DIR/.built_head" 2>/dev/null)" = "$(git -C "$SRC" rev-parse HEAD)" ] \
  || { say "build $BUILD_DIR was not made from source HEAD (no or other .built_head): run g4_start.sh"; exit 1; }
for c in $REQUIRE bcb76d1e 0daa81e52 044f5cace; do
  git -C "$SRC" merge-base --is-ancestor "$c" HEAD 2>/dev/null || { say "build source $SRC does not contain $c: stop"; exit 1; }
done
grep -q 'DOMAIN=${G4_DOMAIN' "$NGC/g4/run_g4.sh" && grep -q 'DOMAIN=${H4_DOMAIN' "$NGC/h4/run_h4.sh" \
  && grep -q '^stop_launch()' "$NGC/h4/run_h4.sh" && domain_ok 86 > /dev/null && domain_ok 87 > /dev/null \
  || { say "runner is not the fixed one (domain env, stop_launch, domain_ok 86/87): stop"; exit 1; }
say "g4 queue start src=$SRC head=$(git -C "$SRC" rev-parse HEAD) build=$BUILD_DIR runs=$R lock=$HEAVY_LOCK scenes='$SCENES' time_no_stop=${TIME_NO_STOP:-0}"

judge_env() {  # h4_judge.py는 rosbag2_py가 있어야 한다: 서브셸에서 환경을 읽고 돈다
  ( # shellcheck disable=SC1090
    source "$W6_ENV" && source "$BUILD_DIR/local_setup.bash" && "$@" )
}

scene() {  # $1 g4|h4. 끝 코드 0 세 판 판정함, 4 같은 까닭 두 번, 3 판정 불가, 1 돌 수 없음
  local s=$1 dom i rc dir j why k
  declare -A seen=()
  dom=$([ "$s" = g4 ] && echo 86 || echo 87)
  for i in 1 2 3; do
    if [ "$s" = g4 ]; then bash "$NGC/g4/run_g4.sh" 1 "$i"; rc=$?; dir=$R/g4/run$i
    else bash "$NGC/h4/run_h4.sh" 1 "$i"; rc=$?; dir=$R/h4/${i}_on; fi
    say "$s run $i runner rc=$rc"
    case $rc in 0|3|4) ;; *) say "$s run $i could not run (rc=$rc): stop"; return 1 ;; esac
    if [ "$s" = h4 ] && [ -e "$dir/DONE" ]; then
      rm -f "$dir/judge_one.jsonl"
      judge_env python3 "$NGC/h4/h4_judge.py" "$dir" > "$dir/judge_one.jsonl" 2> "$dir/judge_one.err"
      say "$s run $i h4_judge rc=$?"
    fi
    [ -d "$dir" ] && rm -f "$dir/dock.json" "$dir/g4_run.json"
    [ -d "$dir" ] && { python3 "$D/dock_check.py" "$dir" --json "$dir/dock.json" > "$dir/dock.txt" 2>&1; say "$s run $i dock rc=$?"; }
    j=$(python3 "$D/g4_judge.py" run "$s" "$dir" "$dom") || { say "$s run $i g4_judge error: $j"; return 3; }
    [ -d "$dir" ] && echo "$j" > "$dir/g4_run.json"
    say "$s run $i judged: $j"
    why=$(python3 -c 'import json,sys; j=json.loads(sys.argv[1]); print("UNDET" if j["undetermined"] else " ".join(j["reasons"]))' "$j") \
      || { say "$s run $i cannot read the judgement: stop"; return 3; }
    [ "$why" = UNDET ] && { say "$s run $i undetermined: stop"; return 3; }
    for k in $why; do
      if [ "${TIME_NO_STOP:-0}" = 1 ]; then case $k in time:*|h4:cleaner_o_in_sum_le_274.5)
        say "$s run $i: '$k' judged and recorded, not counted for the stop rule (TIME_NO_STOP=1)"; continue ;; esac; fi
      seen[$k]=$(( ${seen[$k]:-0} + 1 ))
      [ "${seen[$k]}" -ge 2 ] && { say "$s: same failure '$k' twice: stop"; return 4; }
    done
  done
  return 0
}

st=0
for s in $SCENES; do
  scene "$s"; st=$?
  python3 "$NGC/regress.py" "$R" --scene "$s" --json "$R/regress_$s.json" >> "$LOG" 2>&1; say "$s regress rc=$? (기록만)"
  [ "$st" = 0 ] || break
done
mapfile -t H < <(for d in "$R"/h4/*_on; do [ -e "$d/DONE" ] && echo "$d"; done)
if [ "${#H[@]}" -gt 0 ]; then
  judge_env python3 "$NGC/h4/h4_judge.py" "${H[@]}" > "$R/h4_judge_all.jsonl" 2> "$R/h4_judge_all.err"
  say "h4 three-run judge rc=$?"
fi
python3 "$D/g4_judge.py" final "$R" "$SCENES" >> "$LOG" 2>&1; fin=$?
[ "$fin" = 2 ] && fin=3                    # 종합 판정 도구 오류 = 판정 불가
[ "$st" = 3 ] && [ "$fin" = 0 ] && fin=3   # 장면이 판정 불가로 멈췄으면 지킴으로 끝내지 않는다
say "g4 queue end: scene status=$st final=$fin (0 지킴, 4 못 지킴, 3 판정 불가) -> $R/g4_verdict.json"
[ "$st" = 1 ] && exit 1
exit $fin
