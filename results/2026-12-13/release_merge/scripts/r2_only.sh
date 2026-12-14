#!/usr/bin/env bash
# merge_check.sh의 R2만 다시 돈다(12-13 일시정지로 R2 pytest가 끊긴 뒤). R1 · R0는 같은 커밋에서 이미 통과했어야 하고,
# 빌드 트리가 그 커밋 그대로여야 한다(HEAD · install/.built_head 둘 다 REL). nice 19(칸 1 Gazebo 판의 실시간 비를 지키려고).
REL=$1 TAG=$2
# 시험 항목 수(공백으로 나눈 낱말)를 센다: 공백만 든 PY · GT도 빈 목록이다
n_items() { echo $#; }
# shellcheck disable=SC2086
[ "$(set -f; n_items $PY $GT)" -gt 0 ] || { echo "PY and GT have no R2 suite to run, refused"; exit 1; }
B=$HOME/gg_build/r1214; SRC=$B/release/src; M=$B/merge_$TAG; S=$M/summary.txt
LOCK_PIN=$HOME/.s1211_pinned.lock
exec 9> "$B/.rel_headless.lock"
flock -n 9 || { echo "another headless run holds $B"; exit 1; }
log() { echo "$(date -Is) $*" | tee -a "$S"; }
unset GIT_DIR GIT_WORK_TREE
full=$(git -C "$SRC" rev-parse "$REL") || exit 1
[ "$(git -C "$SRC" rev-parse HEAD)" = "$full" ] && [ "$(cat "$SRC/install/.built_head")" = "$full" ] \
  || { log "R2 rerun refused: build tree is not $REL"; exit 1; }
grep -q "R1 rc=0" "$S" && grep -q "R0 rc=0 R0 PASS" "$S" || { log "R2 rerun refused: R1/R0 not passed in $S"; exit 1; }
log "R2 rerun on the same build (nice 19) PY=[$PY] GT=[$GT]"
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source "$SRC/install/setup.bash"
export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=39 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
r2=PASS
for spec in $PY; do
  IFS=: read -r name cwd tgt pin <<< "$spec"
  [ -e "$SRC/$cwd/$tgt" ] || { log "R2 $name absent"; r2=FAIL; continue; }
  cmd=(timeout -k 30 5400 nice -n 19 python3 -m pytest -q -p no:cacheprovider "$tgt")
  if [ -n "$pin" ]; then (cd "$SRC/$cwd" && flock "$LOCK_PIN" "${cmd[@]}") > "$M/$name.log" 2>&1
  else (cd "$SRC/$cwd" && "${cmd[@]}") > "$M/$name.log" 2>&1; fi
  rc=$?
  log "R2 $name rc=$rc $(grep -E '(passed|failed|error|no tests ran)' "$M/$name.log" | tail -1)"
  [ "$rc" = 0 ] || r2=FAIL
done
if [ -n "$GT" ]; then
  (cd "$SRC" && for p in $GT; do rm -rf "build/$p/test_results"; done \
    && timeout 3600 nice -n 19 colcon test --packages-select $GT --event-handlers console_direct-) > "$M/gtest.log" 2>&1
  grc=$?
  (cd "$SRC" && colcon test-result --test-result-base build --verbose) > "$M/gtest_result.txt" 2>&1; trc=$?
  log "R2 gtest($GT) run rc=$grc result rc=$trc $(grep -E '^Summary:' "$M/gtest_result.txt" | tail -1)"
  [ "$grc" = 0 ] && [ "$trc" = 0 ] || r2=FAIL
fi
log "merge_check $TAG $full R1 PASS R0 PASS R2 $r2 (R2 rerun)"
[ "$r2" = PASS ]
