#!/usr/bin/env bash
# rel_gz_loop.sh의 장면 큐가 장면 끝 코드마다 멈추거나 다음 장면으로 가는지 본다(ROS · Gazebo 없이, 가짜 scene_do).
#   bash tests/test_rel_gz_loop.sh   → 끝 줄 "test_rel_gz_loop: PASS" · 끝 코드 0
# REL_GZ_ON_FAIL=stop(기본): 불합격(4) · 판정 불가(3)면 멈춘다(README 0.3). continue: 그 장면을 기록하고 다음 장면으로 간다
# (12-12 15:00 사용자 규칙 "결과마다 기록하고 끝까지 돈다", README 0.9). 판을 돌 수 없음(1)은 두 경우 모두 멈춘다.
here=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
# shellcheck disable=SC1091
. "$here/../rel_gz_loop.sh" || { echo "test_rel_gz_loop: cannot source rel_gz_loop.sh"; exit 1; }
fails=0
declare -A CODE
ran=()
scene_do() { ran+=("$1"); return "${CODE[$1]:-0}"; }
say() { :; }
check() {  # $1 이름, $2 모드(빈 값이면 변수 없음), $3 r5 $4 r6 $5 r7 끝 코드, $6 기대한 돈 장면, $7 기대한 st, $8 기대한 함수 끝 코드
  local name=$1 mode=$2 want_ran=$6 want_st=$7 want_rc=$8 rc
  CODE=([r5]=$3 [r6]=$4 [r7]=$5); ran=(); st=x
  if [ -n "$mode" ]; then REL_GZ_ON_FAIL=$mode run_scenes r5 r6 r7; rc=$?
  else unset REL_GZ_ON_FAIL; run_scenes r5 r6 r7; rc=$?; fi
  if [ "${ran[*]}" = "$want_ran" ] && [ "$st" = "$want_st" ] && [ "$rc" = "$want_rc" ]; then echo "ok   $name"
  else echo "FAIL $name: ran='${ran[*]}' st=$st rc=$rc (want '$want_ran' st=$want_st rc=$want_rc)"; fails=$((fails + 1)); fi
}
check "default stops on a failed scene"           ""       4 0 0 "r5"       4 0
check "stop stops on an undetermined scene"       stop     0 3 0 "r5 r6"    3 0
check "stop goes on after an intermittent scene"  stop     5 0 4 "r5 r6 r7" 4 0
check "continue runs every scene after failures"  continue 4 3 0 "r5 r6 r7" 0 0
check "continue keeps the last scene's status"    continue 0 0 4 "r5 r6 r7" 4 0
check "continue still stops when a scene cannot run" continue 1 0 0 "r5"   1 0
check "a bad mode is refused before any scene"    maybe    0 0 0 ""         x 1
[ "$fails" = 0 ] && { echo "test_rel_gz_loop: PASS"; exit 0; }
echo "test_rel_gz_loop: FAIL ($fails)"; exit 1
