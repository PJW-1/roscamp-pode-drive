#!/usr/bin/env bash
# 남쪽 통로 미루기(clean_aisle_defer) Gazebo 판(사용자 12-13 16:15 지시 3, 기준 README.md 2절).
#   MSYS_NO_PATHCONV=1 wsl -e bash <빌드 소스>/results/2026-12-13/clean_aisle_defer/gz/run_ad.sh <판 도구 커밋>
# 빌드는 관제 코드 커밋(빌드 소스 ../SHA)으로 하고, 그 뒤 커밋은 이 폴더(results/2026-12-13/clean_aisle_defer/)만
# 바꿔야 한다. 그 파일들은 빌드 소스에 옮겨 둔다(ad_patch.sh). 이 실행기는 둘 다 확인한 뒤에만 돈다.
# 칸 1(~/ros2camp/.heavy_run.lock)을 기다려 쥔다(AD_LOCK_WAIT=0이면 차 있을 때 75로 끝난다).
# 판 차례: 끔 1 → 켬 1 → 켬 2 → 끔 2 → 켬 3 → 켬 4 → 끔 3 → 켬 5(같은 빌드, 같은 장면, 시각에 따른 치우침을 섞는다).
# 실행기는 창 2 kit 커밋 KIT_SHA의 b2140 H4 실행기 사본(run_h4_ad.sh: 파라미터 사본만 바꿈)이다. kit은 시작할 때마다
# 그 커밋을 git archive로 KIT 폴더에 새로 풀고, run_h4_ad.sh만 이 빌드 소스에서 그 안의 b2140/ngc/h4/에 넣는다.
# 빌드 소스는 BUILD_SHA로 빌드했어야 하고, 소스 트리 전체가 판 도구 커밋 내용과 같아야 한다(tar --compare).
# 판마다: h4_judge.py(judge_one.jsonl) → dock_check.py(dock.json) → rel_gz_judge.py run h4(raw)
#        → aisle_stand.py(빌드 소스로 재생) → ad_judge.py run. 불합격 · 판정 못 함이어도 다음 판으로 간다.
# 판을 돌 수 없음(실행기 끝 코드가 0 · 3 · 4 밖)은 같은 판을 한 번 더 띄우고, 또 그러면 멈춘다(같은 실패 두 번).
# 끝 코드: ad_judge.py final(0 합격, 4 불합격, 3 판정 못 함), 1 설정 문제 · 멈춤, 75 칸이 차 있음(AD_LOCK_WAIT=0)
# AD_DRY=1이면 칸을 쥐기 전 확인(빌드 · kit · 파일)까지만 하고 0으로 끝난다
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
REL=$1
[ -n "$REL" ] || { echo "usage: run_ad.sh <commit>"; exit 1; }
KIT_SHA=a20c966e7
BUILD_SHA=bfc7797da  # README 2.1의 빌드(관제 코드 커밋)
L=$HOME/ros2camp/.heavy_run.lock
G=/mnt/c/Users/pjw/ros2camp/pode-drive
ROOT=${ROOT:-$HOME/gz_runs/aisle1213}
BUILD_DIR=${BUILD_DIR:-$HOME/gg_build/rs1210/aisle1213/src/install}
SRC=$(cd "$BUILD_DIR/.." && pwd) || exit 1
KIT=${KIT:-$HOME/gg_build/rs1210/aisle1213/kit}
W6_ENV=${W6_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}
DOMAIN=88
ORDER=(off on on off on on off on)
[ -e "$ROOT" ] && { echo "ROOT=$ROOT already exists: use a new ROOT"; exit 1; }
[ "$HERE" = "$SRC/results/2026-12-13/clean_aisle_defer/gz" ] || { echo "run this from the build source copy ($SRC)"; exit 1; }
full=$(git -C "$G" rev-parse --verify "$REL^{commit}") || exit 1
built=$(cat "$SRC/../SHA" 2>/dev/null)
[ "$built" = "$(git -C "$G" rev-parse --verify "$BUILD_SHA^{commit}")" ] \
  || { echo "build source commit '$built' is not BUILD_SHA $BUILD_SHA"; exit 1; }
[ "$(cat "$BUILD_DIR/.built_head" 2>/dev/null)" = "$built" ] \
  || { echo "build $BUILD_DIR was not made from the build source commit ($built)"; exit 1; }
git -C "$G" merge-base --is-ancestor "$built" "$full" || { echo "$full does not contain the build commit $built"; exit 1; }
for f in $(git -C "$G" diff --name-only "$built" "$full"); do
  case $f in results/2026-12-13/clean_aisle_defer/*) ;; *) echo "change after the build outside the kit: $f"; exit 1 ;; esac
  git -C "$G" show "$full:$f" | cmp -s - "$SRC/$f" || { echo "build source $f is not the $full copy"; exit 1; }
done
# 빌드 소스 전체가 $full 내용과 같은지(권한 · 소유자 · 시각 차이만 허용, 내용 · 크기 · 없는 파일 · 종류 차이는 멈춤)
bad=$(git -C "$G" archive "$full" | tar -d -C "$SRC" 2>&1 | grep -vE ': (Mode|Uid|Gid|Mod time) differs$' | head -5)
[ -z "$bad" ] || { echo "build source $SRC differs from $full: $bad"; exit 1; }
# 설치본(--symlink-install)의 fleet_core가 위에서 확인한 소스 파일을 가리키는지(바뀐 관제 코드가 이 패키지에 있다)
# 작업 폴더의 fleet_core를 먼저 읽지 않게 /tmp에서, 스크립트 폴더를 경로에 넣지 않는 -P로 돈다
( cd /tmp && source "$W6_ENV" >/dev/null 2>&1 && source "$BUILD_DIR/local_setup.bash" >/dev/null 2>&1 && python3 -P - "$SRC" <<'PY'
import os, sys
import fleet_core, fleet_core.common.params as p, fleet_core.traffic.zone.cleaning as cl
src = os.path.realpath(sys.argv[1]) + "/"
bad = [f for f in (fleet_core.__file__, p.__file__, cl.__file__, p.DEFAULT_PARAMS) if not os.path.realpath(f).startswith(src)]
sys.exit(f"installed fleet_core files outside the build source: {bad}" if bad else 0)
PY
) || { echo "installed fleet_core is not the verified build source"; exit 1; }
# kit은 시작할 때마다 커밋에서 새로 푼다(남은 폴더의 내용을 믿지 않는다)
rm -rf "$KIT"; mkdir -p "$KIT"
git -C "$G" archive "$KIT_SHA" results/2026-12-12/release_demo_1214 results/2026-12-11 results/2026-12-02/cleaner_h4 \
  | tar -x -C "$KIT" || { echo "kit archive failed"; exit 1; }
git -C "$G" rev-parse "$KIT_SHA" > "$KIT/DONE"
B2=$KIT/results/2026-12-12/release_demo_1214/b2140
NGC=$B2/ngc
J=$KIT/results/2026-12-12/release_demo_1214/scripts/rel_gz_judge.py
DOCK=$KIT/results/2026-12-11/team_dev_sync/g4/dock_check.py
STAND=$SRC/results/2026-12-13/clean_aisle_defer/aisle_stand.py
# kit 안 h4_judge.py 사본은 저장소 뿌리를 자기 깊이로 세어 analyze_h4를 못 찾는다: 빌드 소스(release 트리)의 같은 판정기를 쓴다
HJ=$SRC/results/2026-12-11/narrow_gap_costmap/scripts/h4/h4_judge.py
cmp -s "$HJ" "$NGC/h4/h4_judge.py" || { echo "release tree h4_judge.py differs from the kit copy"; exit 1; }
AJ=$HERE/ad_judge.py
cp "$HERE/run_h4_ad.sh" "$NGC/h4/run_h4_ad.sh" || exit 1
for f in "$J" "$DOCK" "$STAND" "$AJ" "$NGC/h4/run_h4_ad.sh" "$NGC/h4/h4_judge.py" "$NGC/common.sh"; do
  [ -f "$f" ] || { echo "no $f"; exit 1; }
done
if [ "${AD_DRY:-0}" = 1 ]; then  # 칸을 쥐기 직전까지의 확인만 하고 끝낸다
  echo "dry: checks passed (tools $full, build $built, kit $(cat "$KIT/DONE"))"; exit 0
fi
exec 9>>"$L"
if [ "${AD_LOCK_WAIT:-1}" = 0 ]; then
  flock -n 9 || { echo "$(date '+%F %T') slot 1 busy: not started"; exit 75; }
else
  echo "$(date '+%F %T') waiting for slot 1"
  flock 9 || { echo "flock failed"; exit 1; }
fi
mkdir -p "$ROOT"
LOG=$ROOT/run_ad.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
say "slot 1 taken by pid $$ (aisle1213) tools=$full build=$built at $BUILD_DIR kit=$(cat "$KIT/DONE")"
printf 'tools %s\nbuild %s\nkit %s\n' "$full" "$built" "$(cat "$KIT/DONE")" > "$ROOT/rel_commit.txt"
sha256sum "$HERE"/*.sh "$HERE"/*.py "$STAND" "$NGC/h4/run_h4_ad.sh" > "$ROOT/tools.sha256"
export HEAVY_LOCK=$L HEAVY_LOCK_HELD=1 BUILD_DIR H4_DOMAIN=$DOMAIN
export GZ_CHAIN=aisle1213_$$ GZ_GUARD_DIR=$ROOT/guard

judge_env() { ( # shellcheck disable=SC1090
  source "$W6_ENV" && source "$BUILD_DIR/local_setup.bash" && "$@" ); }

run_one() {  # $1 off|on $2 번호. 0 판정함, 1 돌 수 없음, 3 판정 도구 오류
  local mode=$1 i=$2 dir=$ROOT/h4/$2_$1 rc name=$1_run$2
  AD_MODE=$mode R=$ROOT bash "$NGC/h4/run_h4_ad.sh" 1 "$i"; rc=$?
  case $rc in 0|3|4) ;; *) say "$name could not run (rc=$rc)"; return 1 ;; esac
  say "$name runner rc=$rc"
  if [ -e "$dir/DONE" ]; then
    rm -f "$dir/judge_one.jsonl"
    judge_env python3 "$HJ" "$dir" > "$dir/judge_one.jsonl" 2> "$dir/judge_one.err"
    say "$name h4_judge rc=$?"
  fi
  if [ -d "$dir" ]; then
    rm -f "$dir/dock.json"
    python3 "$DOCK" "$dir" --json "$dir/dock.json" > "$dir/dock.txt" 2>&1; say "$name dock rc=$?"
    rm -f "$dir/aisle_stand.json"
    (cd /tmp && nice -n 10 python3 "$STAND" "$dir" --tree "$SRC" --json "$dir/aisle_stand.json") \
      > "$dir/aisle_stand.txt" 2>&1
    say "$name aisle_stand rc=$? $(grep -E '^max_stand' "$dir/aisle_stand.txt")"
  fi
  local j
  j=$(python3 "$J" run h4 "$dir" "$DOMAIN") || { say "$name rel_gz_judge error: $j"; return 3; }
  echo "$j" > "$ROOT/$name.raw.json"
  python3 "$AJ" run "$mode" "$ROOT/$name.raw.json" "$dir/aisle_stand.json" "$dir" > "$ROOT/$name.json" \
    || { say "$name ad_judge error"; return 3; }
  say "$name judged: $(cat "$ROOT/$name.json")"
  return 0
}

declare -A n=([off]=0 [on]=0)
for mode in "${ORDER[@]}"; do
  n[$mode]=$(( n[$mode] + 1 ))
  i=${n[$mode]}
  run_one "$mode" "$i"; rc=$?
  if [ "$rc" = 1 ]; then
    say "${mode}_run$i: start once more (could not run)"
    run_one "$mode" "$i"; rc=$?
    [ "$rc" = 1 ] && { say "${mode}_run$i could not run twice: stop (same failure twice)"; exit 1; }
  fi
  [ "$rc" = 3 ] && say "${mode}_run$i: judge tool error, recorded as missing"
done
python3 "$AJ" final "$ROOT" --json "$ROOT/ad_verdict.json" | tee -a "$LOG"; fin=${PIPESTATUS[0]}
say "aisle1213 end final=$fin (0 합격, 4 불합격, 3 판정 못 함); slot 1 released"
exit "$fin"
