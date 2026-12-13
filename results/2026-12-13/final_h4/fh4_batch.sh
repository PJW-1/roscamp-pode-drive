#!/usr/bin/env bash
# 마지막 H4 묶음(창 2, 사용자 12-13 18:30 지시 C, 칸 1 잠금 순서 맨 끝): release/demo-1214b 끝 빌드로
#   R0(월요일 프로필로 관제 파라미터 사본) → 장애물 없는 H4 1 ~ 3_on → 카트(s2) H4 4 ~ 5_on
#   → 마커 도킹 미리 보기 H4 6 ~ 7_on(사본에서 dock_front만 true, 시뮬 도킹 대역, 사용자 12-13 23:45) → 종합.
#   FH4_CLEAN_AVOID=on|off MSYS_NO_PATHCONV=1 wsl -e bash <이 스크립트> <REL 커밋> [첫 번호=1] [끝 번호=7]
#   FH4_CLEAN_AVOID: 창 1 A3가 합격해 clean_avoid가 release와 월요일 프로필에 들어갔으면 on, 아니면 off(판정기가 사본과 대조).
#   (Windows에서 부를 때는 WSLENV=FH4_CLEAN_AVOID/u도 준다)
# 빌드: ~/gg_build/r1214/release/src(merge_check.sh가 그 커밋으로 만든 것, install/.built_head = REL)를 쓴다.
#   묶음 동안 ~/gg_build/r1214/.rel_headless.lock을 쥐어 합치기 확인이 그 빌드를 다시 만들지 못하게 한다(판 프로세스에는
#   넘기지 않는다).
# 판마다 run_fh4.sh가 무거운 작업 잠금(칸 1)을 쥐고 놓는다. 무효 판(끝 코드 5)은 옮겨 두고 같은 번호를 다시(세 번까지).
# 판을 돌 수 없음(1 · 2 · 그 밖)은 한 번 더 띄우고, 또 그러면 멈춘다(같은 실패 두 번, 사용자 12-13 18:30).
# 끝 코드: fh4_judge.py final(1 ~ 5판으로: 0 둘 다 PASS, 4 FAIL 있음, 3 그 밖. 도킹 판은 final.json에 따로), 1 설정 문제 · 멈춤
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
REL=$1; FIRST=${2:-1}; LAST=${3:-7}
[ -n "$REL" ] || { echo "usage: fh4_batch.sh <release commit> [first=1] [last=5]"; exit 1; }
case "$FIRST$LAST" in *[!0-9]*) echo "first and last must be numbers"; exit 1 ;; esac
KIT=${KIT:-/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts}
B=$HOME/gg_build/r1214
SRC=$B/release/src
INSTALL=$SRC/install
DOMAIN=${FH4_DOMAIN:-88}
# 월요일 운반 로봇 goal controller는 A3g 하나(demo_1214.conf NAV_CTL=a3g). 다른 값은 받지 않는다(판정기도 A3g를 요구)
[ -z "${FH4_GOAL:-}" ] || [ "$FH4_GOAL" = FollowPathMPPI_G_settle_A3_e_f_g ] || { echo "FH4_GOAL must be the A3g block"; exit 1; }
export FH4_GOAL=FollowPathMPPI_G_settle_A3_e_f_g
case ${FH4_CLEAN_AVOID:-} in on|off) export FH4_CLEAN_AVOID ;; *) echo "FH4_CLEAN_AVOID must be on or off"; exit 1 ;; esac
export CA_WHEEL=${CA_WHEEL-real}
unset GIT_DIR GIT_WORK_TREE
exec 8> "$B/.rel_headless.lock"
flock -n 8 || { echo "$B/.rel_headless.lock is held (a merge check is running): not started"; exit 1; }
head=$(git -C "$SRC" rev-parse HEAD 2>/dev/null) || { echo "no build source $SRC"; exit 1; }
want=$(git -C "$SRC" rev-parse "$REL^{commit}" 2>/dev/null)
[ -n "$want" ] && [ "$head" = "$want" ] || { echo "build source HEAD $head is not REL $REL (run merge_check.sh $REL final first)"; exit 1; }
[ "$(cat "$INSTALL/.built_head" 2>/dev/null)" = "$head" ] || { echo "$INSTALL was not built from $head"; exit 1; }
ROOT=${FH4_ROOT:-$HOME/gz_runs/r1214/final_h4_$(git -C "$SRC" rev-parse --short=9 HEAD)}
if [ "$FIRST" = 1 ] && [ -e "$ROOT" ]; then echo "ROOT=$ROOT exists: give FH4_ROOT or a later first number"; exit 1; fi
# 이어 돌 때(첫 번호 2 이상)는 같은 커밋 · 같은 clean_avoid 기대로 만든 뿌리여야 한다(다른 빌드의 판이 섞이지 않게)
if [ -e "$ROOT" ]; then
  [ "$(cat "$ROOT/rel_commit.txt" 2>/dev/null)" = "$head" ] || { echo "$ROOT was made for another commit: stop"; exit 1; }
  [ "$(cat "$ROOT/clean_avoid.txt" 2>/dev/null)" = "$FH4_CLEAN_AVOID" ] || { echo "$ROOT was made with another FH4_CLEAN_AVOID: stop"; exit 1; }
fi
mkdir -p "$ROOT"
LOG=$ROOT/fh4_batch.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
say "fh4 batch REL=$head runs $FIRST..$LAST domain=$DOMAIN goal=$FH4_GOAL clean_avoid=$FH4_CLEAN_AVOID wheel=${CA_WHEEL:-launch default} kit=$(git -C "$HERE" rev-parse --short HEAD)"
[ -e "$ROOT/rel_commit.txt" ] || echo "$head" > "$ROOT/rel_commit.txt"
[ -e "$ROOT/clean_avoid.txt" ] || echo "$FH4_CLEAN_AVOID" > "$ROOT/clean_avoid.txt"
# R0: 월요일 프로필(demo_1214.conf)로 실물 키트가 만드는 관제 파라미터 사본과 그 검사(키트 r0_profile.sh)
if [ ! -s "$ROOT/r0/params_check.json" ]; then
  bash "$KIT/r0_profile.sh" "$SRC" "$ROOT/r0" > "$ROOT/r0.out" 2>&1; r0=$?
  say "R0 rc=$r0 $(grep -E '^R0 ' "$ROOT/r0.out" | tail -1)"
  [ "$r0" = 0 ] && grep -q '^R0 PASS' "$ROOT/r0.out" || { say "R0 did not pass: stop"; exit 1; }
fi
export FH4_PARAMS=$ROOT/r0/fleet_params_demo_1214.yaml FH4_WANT=$ROOT/r0/params_check.json
export CA_INSTALL=$INSTALL CA_RUNS=$ROOT CA_LOCK_WAIT_S=0
[ -s "$FH4_PARAMS" ] && [ -s "$FH4_WANT" ] || { say "no R0 params copy in $ROOT/r0: stop"; exit 1; }
# 도킹 판 사본: 월요일 사본에서 dock_front 줄 하나만 true로(다른 줄이 바뀌거나 그 줄이 없으면 멈춤)
DOCK_PARAMS=$ROOT/r0/fleet_params_dock.yaml
sed -E 's/^dock_front:[[:space:]]*false([[:space:]]|$)/dock_front: true\1/' "$FH4_PARAMS" > "$DOCK_PARAMS"
nd=$(diff "$FH4_PARAMS" "$DOCK_PARAMS" | grep -c '^>')
if [ "$nd" != 1 ] || ! diff "$FH4_PARAMS" "$DOCK_PARAMS" | grep -qE '^> dock_front: true'; then
  say "dock params copy: expected one changed dock_front line, got $nd: stop"; exit 1
fi
# 묶음이 신호를 받으면 도는 판 실행기에 TERM을 넘겨(실행기 trap이 판을 끈다) 끝날 때까지 기다린 뒤 끝낸다.
# 실행기는 빌드 잠금 fd 8을 물려받아, 묶음이 먼저 죽어도 판이 끝날 때까지 빌드를 다시 만들지 못한다
rpid=""
trap 'say "batch signal: stopping run $rpid"; [ -n "$rpid" ] && { kill -TERM "$rpid" 2>/dev/null; wait "$rpid"; }; exit 130' INT TERM HUP
cannot=0
for n in $(seq "$FIRST" "$LAST"); do
  scene=""; params=$FH4_PARAMS
  [ "$n" -ge 4 ] && scene=s2
  [ "$n" -ge 6 ] && { scene=dock; params=$DOCK_PARAMS; }
  [ "$n" -ge 8 ] && { say "run number $n is past the plan (1 ~ 7): stop"; exit 1; }
  out=$ROOT/h4/${n}_on
  if [ -s "$out/fh4.json" ]; then say "${n}_on judged before, skip"; continue; fi
  [ -e "$out" ] && { mv -T "$out" "$out.aborted_$(date +%m%d_%H%M%S)" || { say "cannot move $out aside: stop"; exit 1; }; }
  for try in 1 2 3; do
    say "${n}_on try $try start (scene ${scene:-none})"
    FH4_PARAMS=$params bash "$HERE/run_fh4.sh" "$n" "$DOMAIN" $scene &
    rpid=$!
    wait "$rpid"; rc=$?
    rpid=""
    say "${n}_on try $try rc=$rc $(head -c 300 "$out/fh4.txt" 2>/dev/null | tail -c 300)"
    case $rc in
      0|3|4) cannot=0; break ;;
      5) cannot=0
         mv -T "$out" "$out.invalid_$try" || { say "cannot move $out aside: stop"; exit 1; }
         [ "$try" = 3 ] && say "${n}_on invalid three times: left undetermined" ;;
      *) cannot=$((cannot + 1))
         [ -e "$out" ] && { mv -T "$out" "$out.cannot_$try" || { say "cannot move $out aside: stop"; exit 1; }; }
         [ "$cannot" -ge 2 ] && { say "${n}_on could not run twice in a row (rc=$rc): stop"; exit 1; } ;;
    esac
  done
done
python3 "$HERE/fh4_judge.py" final "$ROOT/h4" --json "$ROOT/final.json" | tee -a "$LOG"; fin=${PIPESTATUS[0]}
say "fh4 batch end final=$fin (runs 1 ~ 5: 0 both scenes PASS, 4 FAIL, 3 otherwise; dock runs 6 ~ 7 in final.json \"dock\")"
exit "$fin"
