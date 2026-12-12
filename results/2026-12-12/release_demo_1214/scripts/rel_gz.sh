#!/usr/bin/env bash
# release/demo-1214 회귀의 Gazebo 몫(README 0절 R5 ~ R7). 칸 하나를 바깥에서 쥐고 그 안에서 모두 돈다.
# 사용(WSL):
#   flock -n ~/ros2camp/.heavy_run.lock env HEAVY_LOCK=$HOME/ros2camp/.heavy_run.lock HEAVY_LOCK_HELD=1 \
#     REL=<release 커밋> R=$HOME/gz_runs/r1214/<새 폴더> bash <이 스크립트>
#   BUILD_DIR(기본 ~/gg_build/r1214/release/src/install)는 rel_headless.sh가 만든 release 빌드여야 한다.
# 차례: R5 운반 왕복(창 3 g4/run_g4.sh, 도메인 86) → R6 H4(h4/run_h4.sh, 87) → R7 청소 칸 두 판(cleaner_cell.sh, 88).
#   판마다 그 판정(judge_gz · h4_judge · cleaner_judge)과 도크 확인(dock_check.py, R5 · R6)을 돌고, rel_gz_judge.py run이 실패 까닭을 낸다.
#   R5 · R6은 첫 판에 기능 항목 실패가 있으면 같은 장면을 한 번 더 돈다(번호 2). R7은 늘 두 판.
#   같은 항목이 두 판에서 실패하면(FAIL) 또는 판정 불가면 큐를 멈춘다. 간헐(INTERMITTENT)은 다음 장면으로 간다.
#   REL_GZ_ON_FAIL=continue면 FAIL · 판정 불가도 기록하고 다음 장면으로 간다(README 0.9, 큐는 rel_gz_loop.sh).
#   끝에 rel_gz_judge.py final이 R/rel_gz_verdict.json을 쓴다.
# 끝 코드: 0 모두 합격, 4 불합격, 5 간헐(합격 아님), 3 판정 불가, 1 설정 문제로 시작 못 함 · 판을 돌 수 없음
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
: "${REL:?set REL to the release commit}" "${R:?set R to a new run folder}"
BUILD_DIR=${BUILD_DIR:-$HOME/gg_build/r1214/release/src/install}
[ -d "$BUILD_DIR" ] || { echo "no build $BUILD_DIR (run rel_headless.sh first)"; exit 1; }
SRC=$(cd "$BUILD_DIR/.." && pwd)
NGC=$SRC/results/2026-12-11/narrow_gap_costmap/scripts
DOCK=$(cd "$S/../../../2026-12-11/team_dev_sync/g4" && pwd)/dock_check.py
J=$S/rel_gz_judge.py
[ -f "$NGC/common.sh" ] || { echo "release tree has no $NGC/common.sh"; exit 1; }
# shellcheck disable=SC1091
. "$NGC/common.sh" || exit 1
export G4_DOMAIN=86 H4_DOMAIN=87 CLEANER_DOMAIN=88 BUILD_DIR R HEAVY_LOCK HEAVY_LOCK_HELD
export GZ_CHAIN=rel1214_$$ GZ_GUARD_DIR=$R/guard
for x in g4 h4 cleaner rel_gz_verdict.json; do
  [ -e "$R/$x" ] && { echo "R=$R already has $x: use a new R"; exit 1; }
done
mkdir -p "$R"; LOG=$R/rel_gz.log
case $(readlink -f "$HEAVY_LOCK") in
  "$(readlink -f "$HOME/ros2camp/.heavy_run.lock")"|"$(readlink -f "$HOME/ros2camp/.heavy_run.lock2")") ;;
  *) say "HEAVY_LOCK $HEAVY_LOCK is not one of the two Gazebo slots: stop"; exit 1 ;;
esac
heavy_check || exit 1
need_build || exit 1
head=$(git -C "$SRC" rev-parse HEAD)
[ "$head" = "$(git -C "$SRC" rev-parse "$REL^{commit}" 2>/dev/null)" ] \
  || { say "build source $SRC HEAD $head is not REL $REL: stop"; exit 1; }
[ "$(cat "$BUILD_DIR/.built_head" 2>/dev/null)" = "$head" ] \
  || { say "build $BUILD_DIR was not made from source HEAD (no or other .built_head): run rel_headless.sh"; exit 1; }
grep -q 'DOMAIN=${G4_DOMAIN' "$NGC/g4/run_g4.sh" && grep -q 'DOMAIN=${H4_DOMAIN' "$NGC/h4/run_h4.sh" \
  && grep -q '^stop_launch()' "$NGC/h4/run_h4.sh" && domain_ok 86 > /dev/null && domain_ok 87 > /dev/null \
  && domain_ok 88 > /dev/null || { say "runner is not the fixed one (domain env, stop_launch, domain_ok 86/87/88): stop"; exit 1; }
[ -f "$DOCK" ] || { say "no $DOCK: stop"; exit 1; }
echo "$head" > "$R/rel_commit.txt"   # rel_judge.py final이 헤드리스 쪽 커밋과 견준다
say "rel_gz start REL=$head build=$BUILD_DIR runs=$R lock=$HEAVY_LOCK kit=$S chain=$GZ_CHAIN"

judge_env() {  # h4_judge.py · cleaner_judge.py는 rosbag2_py · fleet_core가 있어야 한다: 서브셸에서 환경을 읽고 돈다
  ( # shellcheck disable=SC1090
    source "$W6_ENV" && source "$BUILD_DIR/local_setup.bash" && "$@" )
}

run_one() {  # $1 항목(r5|r6|r7) $2 번호. 판을 돌고 판정해 $R/<항목>_run<번호>.json을 쓴다. 0 판정함, 1 돌 수 없음, 3 판정 도구 오류
  local item=$1 i=$2 s dom rc dir j
  case $item in
    r5) s=g4; dom=86; bash "$NGC/g4/run_g4.sh" 1 "$i"; rc=$?; dir=$R/g4/run$i
        case $rc in 0|1|3|4) ;; *) say "$item run $i could not run (rc=$rc)"; return 1 ;; esac ;;
    r6) s=h4; dom=87; bash "$NGC/h4/run_h4.sh" 1 "$i"; rc=$?; dir=$R/h4/${i}_on
        case $rc in 0|3|4) ;; *) say "$item run $i could not run (rc=$rc)"; return 1 ;; esac
        if [ -e "$dir/DONE" ]; then
          rm -f "$dir/judge_one.jsonl"
          judge_env python3 "$NGC/h4/h4_judge.py" "$dir" > "$dir/judge_one.jsonl" 2> "$dir/judge_one.err"
          say "$item run $i h4_judge rc=$?"
        fi ;;
    r7) s=clean; dom=88; bash "$S/cleaner_cell.sh" "$i"; rc=$?; dir=$R/cleaner/run$i
        case $rc in 0|3) ;; *) say "$item run $i could not run (rc=$rc)"; return 1 ;; esac
        if [ -e "$dir/DONE" ]; then
          rm -f "$dir/cleaner.json"
          judge_env python3 "$S/cleaner_judge.py" "$dir" --json "$dir/cleaner.json" > "$dir/cleaner_judge.out" 2> "$dir/cleaner_judge.err"
          say "$item run $i cleaner_judge rc=$?"
        fi ;;
  esac
  say "$item run $i runner rc=$rc"
  if [ "$s" != clean ] && [ -d "$dir" ]; then
    rm -f "$dir/dock.json"
    python3 "$DOCK" "$dir" --json "$dir/dock.json" > "$dir/dock.txt" 2>&1; say "$item run $i dock rc=$?"
  fi
  j=$(python3 "$J" run "$s" "$dir" "$dom") || { say "$item run $i rel_gz_judge error: $j"; return 3; }
  echo "$j" > "$R/${item}_run$i.json"
  say "$item run $i judged: $j"
  return 0
}

reasons_of() { python3 -c 'import json,sys; j=json.load(open(sys.argv[1])); print("UNDET" if j["undetermined"] else " ".join(j["reasons"]))' "$1"; }

scene_do() {  # $1 항목. 끝 코드는 rel_gz_judge.py scene(0 · 4 · 5 · 3), 1 판을 돌 수 없음
  local item=$1 why rc
  run_one "$item" 1 || return $?
  why=$(reasons_of "$R/${item}_run1.json") || return 3
  local files=("$R/${item}_run1.json")
  if [ "$item" = r7 ] || { [ -n "$why" ] && [ "$why" != UNDET ]; }; then
    [ "$item" = r7 ] || say "$item run 1 failed ($why): run the scene once more"
    run_one "$item" 2 || return $?
    files+=("$R/${item}_run2.json")
  fi
  python3 "$J" scene "$item" "${files[@]}" > "$R/${item}_scene.json"; rc=$?
  say "$item scene rc=$rc $(head -c 300 "$R/${item}_scene.json")"
  return $rc
}

# shellcheck disable=SC1091
. "$S/rel_gz_loop.sh" || { say "no $S/rel_gz_loop.sh: stop"; exit 1; }
say "scene queue REL_GZ_ON_FAIL=${REL_GZ_ON_FAIL:-stop}"
st=0
run_scenes r5 r6 r7 || exit 1
python3 "$J" final "$R" >> "$LOG" 2>&1; fin=$?
[ "$fin" = 2 ] && fin=3
say "rel_gz end: last scene status=$st final=$fin (0 합격, 4 불합격, 5 간헐, 3 판정 불가) -> $R/rel_gz_verdict.json"
[ "$st" = 1 ] && exit 1
exit $fin
