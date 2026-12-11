#!/usr/bin/env bash
# 팀 dev G4(0.6절) 한 번에: 칸 안에서 WSL 사본을 판 브랜치 끝으로 맞추고, 빌드하고, costmap 1단계 시험을 돈 뒤 G4 큐를 돈다.
# 사용(WSL): flock -n <칸 잠금> env HEAVY_LOCK=<칸 잠금> HEAVY_LOCK_HELD=1 REQUIRE="<기준 커밋> ..." bash g4_start.sh
# 판 브랜치는 개인 저장소의 로컬 브랜치라 사본은 /mnt/c/.../pode-drive/.git(사본의 origin)에서 받는다. worktree 경로(wt/g4-1211)에서
# 받으면 .git 파일의 Windows 경로 때문에 실패하고 사본이 옛 커밋에 남는다(12-11 19:13 빌드 · 1단계 시험이 그래서 옛 main에서 돎).
# 큐 · 판정 도구는 받은 판 트리 안의 사본(results/2026-12-11/team_dev_sync/g4)을 쓴다.
# 끝 코드: g4_queue.sh의 끝 코드(0 · 3 · 4 · 1), 빌드 실패 11, 사본 맞추기 실패 12, 1단계 시험 실패 13
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
B=$HOME/gg_build/s1211/g4; SRC=$B/src; R=${R:-$HOME/gz_runs/s1211g4}
mkdir -p "$R"; LOG=$R/g4_start.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
[ "${HEAVY_LOCK_HELD:-}" = 1 ] || { say "run inside flock on a slot (HEAVY_LOCK_HELD=1)"; exit 1; }
case $(readlink -f "${HEAVY_LOCK:-none}") in  # 빌드 · 시험 전에 칸 잠금을 실제로 쥐었는지 본다(큐도 다시 본다)
  "$(readlink -f "$HOME/ros2camp/.heavy_run.lock")"|"$(readlink -f "$HOME/ros2camp/.heavy_run.lock2")") ;;
  *) say "HEAVY_LOCK ${HEAVY_LOCK:-} is not one of the two Gazebo slots"; exit 1 ;;
esac
flock -n "$HEAVY_LOCK" true 2>/dev/null && { say "slot $HEAVY_LOCK is not held"; exit 1; }
exec 8> "$B/.g4_start.lock"   # 같은 사본을 두 실행이 동시에 바꾸지 않게
flock -n 8 || { say "another g4_start.sh is using $B: stop"; exit 1; }
[ -n "${REQUIRE:-}" ] || { say "set REQUIRE to the commit that holds the 0.6 criteria and these tools"; exit 1; }
RUN_BRANCH=${RUN_BRANCH:-test/team-sync-g4-2026-12-11}   # 12-12 팀 dev H4 3판은 test/team-sync-h4-2026-12-12
cd "$SRC" && git fetch -q origin && git checkout -q -f "origin/$RUN_BRANCH" || { say "cannot check out $RUN_BRANCH"; exit 12; }
for c in $REQUIRE bcb76d1e 0daa81e52 044f5cace; do
  git merge-base --is-ancestor "$c" HEAD || { say "checked-out tree does not contain $c: stop"; exit 12; }
done
Q=$SRC/results/2026-12-11/team_dev_sync/g4
[ -f "$Q/g4_queue.sh" ] || { say "no $Q/g4_queue.sh in the run tree: stop"; exit 12; }
say "src head $(git rev-parse HEAD) ($(git log --oneline -1 | cut -c1-80)) branch=$RUN_BRANCH scenes=${SCENES:-g4 h4} time_no_stop=${TIME_NO_STOP:-0}"
# shellcheck disable=SC1091
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
nice -n 10 colcon build --symlink-install > "$B/build.log" 2>&1; rc=$?
say "build rc=$rc $(grep -E '^Summary' "$B/build.log")"
[ "$rc" = 0 ] || exit 11
git rev-parse HEAD > "$SRC/install/.built_head"   # 큐가 빌드와 소스 HEAD가 같은지 본다
# shellcheck disable=SC1091
source install/setup.bash
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
fail=0
t() {  # $1 폴더, 나머지 pytest 인자. 잠금이 필요한 묶음은 flock을 앞에 둔다
  # 판정은 pytest 요약 줄(“N passed”, “N failed” 등)로 한다. 12-12 01:10: 요약 뒤에 끝날 때 나온
  # 경고 줄(“The following exception was never retrieved …”)을 tail -1로 읽어 통과한 묶음을 실패로 셌다.
  # 요약 줄이 없으면 실패다. 묶음마다 전체 출력은 $B/stage1_<폴더>.log에 남긴다.
  # 끝 코드도 본다: pytest는 모두 통과했을 때만 0이다(중단 · 수집 오류 · 시험 없음은 0이 아님).
  local c=$1 f rc; shift
  f=$B/stage1_${c//\//_}.log
  (cd "$SRC/$c" && "$@") > "$f" 2>&1; rc=$?
  out=$(grep -E '^(=+ )?[0-9]+ (passed|failed|error|errors)\b|^(=+ )?no tests ran' "$f" | tail -1)
  if [ -z "$out" ]; then say "stage1 $c: rc=$rc, no pytest summary line (see $f)"; fail=1; return; fi
  say "stage1 $c: $out (rc=$rc)"
  [ "$rc" = 0 ] || { fail=1; return; }
  case $out in *failed*|*error*) fail=1 ;; *passed*) ;; *) fail=1 ;; esac
}
t pode/pode_nav_config nice -n 10 python3 -m pytest -q -p no:cacheprovider test
t pc/fleet_core nice -n 10 python3 -m pytest -q -p no:cacheprovider test/test_tuck.py
t pode/pode_peer_obstacles nice -n 10 python3 -m pytest -q -p no:cacheprovider test
t sim/fleet_gz_sim flock "$HOME/.s1211_pinned.lock" nice -n 10 python3 -m pytest -q -p no:cacheprovider test
t tools flock "$HOME/.s1211_pinned.lock" nice -n 10 python3 -m pytest -q -p no:cacheprovider test/test_real_pode.py
[ "$fail" = 0 ] || { say "stage1 tests failed: stop before Gazebo (look at the failures first)"; exit 13; }
BUILD_DIR=$SRC/install R=$R REQUIRE="$REQUIRE" bash "$Q/g4_queue.sh"; rc=$?
say "g4_queue rc=$rc"
exit $rc
