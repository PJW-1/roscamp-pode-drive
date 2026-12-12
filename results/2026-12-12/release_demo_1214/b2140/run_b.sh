#!/usr/bin/env bash
# README 0.12 (사용자 12-12 21:40 지시 B): release/demo-1214b 새 끝 빌드에서 Gazebo 여섯 판을 차례로 돈다.
#   r5df0 R5 2판 dock_front 끔(실물 설정) → r6pk0 R6 2판 cleaner_plan_keep:=false(실물 설정) → r5def R5 2판 시뮬 기본.
#   MSYS_NO_PATHCONV=1 wsl -e bash <이 스크립트> <REL 커밋>      (칸 1을 스스로 잡는다. 차 있으면 75로 끝난다)
# 판마다 rel_gz_judge.py run(0.9 항목) → b_judge.py run(0.12). 불합격 · 판정 불가여도 다음 판으로 간다(15:00 규칙).
# 판을 돌 수 없음(실행기 끝 코드가 판정 밖)은 같은 판을 한 번 더 띄우고, 또 그러면 멈춘다(같은 실패 두 번).
# 끝 코드: b_judge.py final(0 모두 합격, 4 불합격 있음, 3 그 밖), 1 설정 문제 · 멈춤, 75 칸이 차 있음
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
KIT=$(cd "$S/.." && pwd)
REL=$1
[ -n "$REL" ] || { echo "usage: run_b.sh <release commit>"; exit 1; }
L=$HOME/ros2camp/.heavy_run.lock
ROOT=${ROOT:-$HOME/gz_runs/r1214/b2140}
BUILD_DIR=${BUILD_DIR:-$HOME/gg_build/r1214/release/src/install}
SRC=$(cd "$BUILD_DIR/.." && pwd) || exit 1
NGC=$S/ngc
J=$KIT/scripts/rel_gz_judge.py
BJ=$S/b_judge.py
DOCK=$(cd "$KIT/../../2026-12-11/team_dev_sync/g4" && pwd)/dock_check.py
W6_ENV=${W6_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}
[ -e "$ROOT" ] && { echo "ROOT=$ROOT already exists: use a new ROOT"; exit 1; }
head=$(git -C "$SRC" rev-parse HEAD) || exit 1
[ "$head" = "$(git -C "$SRC" rev-parse "$REL^{commit}" 2>/dev/null)" ] || { echo "build source HEAD $head is not REL $REL"; exit 1; }
[ "$(cat "$BUILD_DIR/.built_head" 2>/dev/null)" = "$head" ] || { echo "build $BUILD_DIR was not made from source HEAD"; exit 1; }
for f in "$J" "$BJ" "$DOCK" "$NGC/g4/run_g4.sh" "$NGC/h4/run_h4.sh" "$NGC/h4/h4_judge.py"; do
  [ -f "$f" ] || { echo "no $f"; exit 1; }
done
exec 9>>"$L"
flock -n 9 || { echo "$(date '+%F %T') slot 1 busy: not started"; exit 75; }
mkdir -p "$ROOT"
LOG=$ROOT/run_b.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
say "slot 1 taken by pid $$ (b2140) REL=$head build=$BUILD_DIR kit=$S"
echo "$head" > "$ROOT/rel_commit.txt"
export HEAVY_LOCK=$L HEAVY_LOCK_HELD=1 BUILD_DIR G4_DOMAIN=86 H4_DOMAIN=87
export GZ_CHAIN=b2140_$$ GZ_GUARD_DIR=$ROOT/guard

judge_env() { ( # shellcheck disable=SC1090
  source "$W6_ENV" && source "$BUILD_DIR/local_setup.bash" && "$@" ); }

run_one() {  # $1 변형 $2 번호. 0 판정함, 1 돌 수 없음, 3 판정 도구 오류
  local v=$1 i=$2 R=$ROOT/$1 s dom rc dir j
  case $v in
    r5df0|r5def)
      s=g4; dom=86; dir=$R/g4/run$i
      if [ "$v" = r5df0 ]; then R=$R G4_DOCK_FRONT=false bash "$NGC/g4/run_g4.sh" 1 "$i"; rc=$?
      else R=$R G4_DOCK_FRONT= bash "$NGC/g4/run_g4.sh" 1 "$i"; rc=$?; fi
      # run_g4.sh: 0 판정함, 3 무효 세 번, 4 두 판 불합격. 1은 설정 · precheck · 가드 · 판정 도구 멈춤이라 돌 수 없음
      case $rc in 0|3|4) ;; *) say "$v run $i could not run (rc=$rc)"; return 1 ;; esac ;;
    r6pk0)
      s=h4; dom=87; dir=$R/h4/${i}_on
      R=$R bash "$NGC/h4/run_h4.sh" 1 "$i"; rc=$?
      case $rc in 0|3|4) ;; *) say "$v run $i could not run (rc=$rc)"; return 1 ;; esac
      if [ -e "$dir/DONE" ]; then
        rm -f "$dir/judge_one.jsonl"
        judge_env python3 "$NGC/h4/h4_judge.py" "$dir" > "$dir/judge_one.jsonl" 2> "$dir/judge_one.err"
        say "$v run $i h4_judge rc=$?"
        # 청소 로봇이 길 유지 없이 떴는지(기록만, 판 뒤에 사람이 본다)
        grep -nE 'pode3.*(plan_keep|plan_kept)|move_plan_source_topic|cleaner_plan_keep' "$dir/launch.log" | head -20 > "$dir/pk_evidence.txt"
      fi ;;
  esac
  say "$v run $i runner rc=$rc"
  if [ -d "$dir" ]; then
    rm -f "$dir/dock.json"
    python3 "$DOCK" "$dir" --json "$dir/dock.json" > "$dir/dock.txt" 2>&1; say "$v run $i dock rc=$?"
  fi
  j=$(python3 "$J" run "$s" "$dir" "$dom") || { say "$v run $i rel_gz_judge error: $j"; return 3; }
  echo "$j" > "$ROOT/${v}_run$i.raw.json"
  python3 "$BJ" run "$v" "$ROOT/${v}_run$i.raw.json" "$dir" > "$ROOT/${v}_run$i.json" \
    || { say "$v run $i b_judge error"; return 3; }
  say "$v run $i judged: $(cat "$ROOT/${v}_run$i.json")"
  return 0
}

for v in r5df0 r6pk0 r5def; do
  for i in 1 2; do
    run_one "$v" "$i"; rc=$?
    if [ "$rc" = 1 ]; then
      say "$v run $i: start once more (could not run)"
      run_one "$v" "$i"; rc=$?
      [ "$rc" = 1 ] && { say "$v run $i could not run twice: stop (README 0.3 같은 실패 두 번)"; exit 1; }
    fi
    [ "$rc" = 3 ] && say "$v run $i: judge tool error, recorded as missing"
  done
done
python3 "$BJ" final "$ROOT" --json "$ROOT/b_verdict.json" | tee -a "$LOG"; fin=${PIPESTATUS[0]}
say "b2140 end final=$fin (0 모두 합격, 4 불합격 있음, 3 그 밖); slot 1 released"
exit "$fin"
