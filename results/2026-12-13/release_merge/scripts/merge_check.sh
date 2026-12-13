#!/usr/bin/env bash
# release/demo-1214b 합치기마다 도는 확인(사용자 12-13 18:30 지시 A): R1 빌드 · R0 프로필 · R2 관련 시험 묶음.
#   PY="<이름>:<cwd>:<대상>[:pin] ..." GT="<CMake 패키지> ..." \
#   MSYS_NO_PATHCONV=1 wsl -e bash <이 스크립트> <커밋> <이름표>
# 칸 밖(nice 10, 작업자 2, -j2). 빌드는 ~/gg_build/r1214/release를 다시 만든다(dx_build.sh와 같은 자리 · 같은 잠금).
# R0 = 키트 r0_profile.sh(test_robots.sh · test_fleet.sh · 프로필 사본 검사). R2 = PY의 pytest 묶음과 GT의 colcon test(gtest)만.
# 기록: ~/gg_build/r1214/merge_<이름표>/summary.txt, 끝 줄 "merge_check <이름표> <커밋> R1 .. R0 .. R2 ..".
# 끝 코드: 0 셋 다 통과, 4 하나라도 실패, 1 설정 문제
REL=$1 TAG=$2
[ -n "$REL" ] && [ -n "$TAG" ] || { echo "usage: merge_check.sh <commit> <tag>"; exit 1; }
# 시험 항목 수(공백으로 나눈 낱말)를 센다: 공백만 든 PY · GT도 빈 목록이다
n_items() { echo $#; }
# shellcheck disable=SC2086
[ "$(set -f; n_items $PY $GT)" -gt 0 ] || { echo "PY and GT have no R2 suite to run, refused"; exit 1; }
KIT=/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts
B=$HOME/gg_build/r1214
W=$B/release
SRC=$W/src
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive/.git
M=$B/merge_$TAG
LOCK_PIN=$HOME/.s1211_pinned.lock
exec 9> "$B/.rel_headless.lock"
flock -n 9 || { echo "another headless run holds $B"; exit 1; }
rm -rf "$M"; mkdir -p "$M"
S=$M/summary.txt
log() { echo "$(date -Is) $*" | tee -a "$S"; }
unset GIT_DIR GIT_WORK_TREE
log "start REL=$REL TAG=$TAG PY=[$PY] GT=[$GT]"
# R1
old=$(git -C "$SRC" rev-parse --short HEAD 2>/dev/null)
[ -n "$old" ] && [ -d "$W/out" ] && { rm -rf "$B/dx_out_$old"; cp -a "$W/out" "$B/dx_out_$old"; }
case $SRC in "$HOME"/gg_build/r1214/release/src) rm -rf "$SRC" ;; *) exit 1 ;; esac
git clone -q --shared --no-checkout "$REPO" "$SRC" || { log "clone failed"; exit 1; }
git -C "$SRC" -c core.autocrlf=false checkout -q --detach "$REL" || { log "checkout failed"; exit 1; }
REL=$(git -C "$SRC" rev-parse HEAD)
D=$B/colcon_defaults_2.yaml
printf 'build:\n  parallel-workers: 2\n' > "$D"
COLCON_DEFAULTS_FILE=$D MAKEFLAGS=-j2 bash "$KIT/full_tests_rel.sh" build "$REL" > "$M/build.out" 2>&1; brc=$?
log "R1 rc=$brc $(head -1 "$W/out/summary.txt" 2>/dev/null)"
r1=FAIL; [ "$brc" = 0 ] && r1=PASS
# R0
bash "$KIT/r0_profile.sh" "$SRC" "$M/r0" > "$M/r0.out" 2>&1; r0rc=$?
log "R0 rc=$r0rc $(grep -E '^R0 ' "$M/r0.out" | tail -1)"
r0=FAIL; [ "$r0rc" = 0 ] && grep -q '^R0 PASS' "$M/r0.out" && r0=PASS
# R2
r2=PASS
if [ "$r1" != PASS ]; then r2=SKIP; log "R2 skipped: no build"; else
  # shellcheck disable=SC1091
  source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
  # shellcheck disable=SC1091
  source "$SRC/install/setup.bash"
  export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=39 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  for spec in $PY; do
    IFS=: read -r name cwd tgt pin <<< "$spec"
    [ -e "$SRC/$cwd/$tgt" ] || { log "R2 $name absent"; r2=FAIL; continue; }
    cmd=(timeout -k 30 5400 nice -n 10 python3 -m pytest -q -p no:cacheprovider "$tgt")
    if [ -n "$pin" ]; then (cd "$SRC/$cwd" && flock "$LOCK_PIN" "${cmd[@]}") > "$M/$name.log" 2>&1
    else (cd "$SRC/$cwd" && "${cmd[@]}") > "$M/$name.log" 2>&1; fi
    rc=$?
    log "R2 $name rc=$rc $(grep -E '(passed|failed|error|no tests ran)' "$M/$name.log" | tail -1)"
    [ "$rc" = 0 ] || r2=FAIL
  done
  if [ -n "$GT" ]; then
    # shellcheck disable=SC2086
    (cd "$SRC" && for p in $GT; do rm -rf "build/$p/test_results"; done \
      && timeout 3600 nice -n 10 colcon test --packages-select $GT --event-handlers console_direct-) > "$M/gtest.log" 2>&1
    grc=$?
    (cd "$SRC" && colcon test-result --test-result-base build --verbose) > "$M/gtest_result.txt" 2>&1; trc=$?
    log "R2 gtest($GT) run rc=$grc result rc=$trc $(grep -E '^Summary:' "$M/gtest_result.txt" | tail -1)"
    [ "$grc" = 0 ] && [ "$trc" = 0 ] || r2=FAIL
  fi
fi
log "merge_check $TAG $REL R1 $r1 R0 $r0 R2 $r2"
[ "$r1$r0$r2" = PASSPASSPASS ] && exit 0
exit 4
