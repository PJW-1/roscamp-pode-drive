#!/usr/bin/env bash
# sets.sh 시험: 지금 저장소의 real_1217.conf를 읽어도 묶음 p · r의 스위치가 프로필 검사를 지나는지(Codex 12-18: conf에 NAV_PROGRESS_S=3.0 ·
# MPPI_REGEN=0을 넣은 뒤 다시 빌드하면 r은 프로필의 3.0이, p는 프로필의 0이 끼어들어 run.sh가 멈췄다)
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../../../.." && pwd); fail=0
source "$HERE/sets.sh"
for s in p r; do
  got=$(set_switches $s; CONF=$REPO/results/2026-12-17/real_3robot/hosts.conf PROFILE=$REPO/tools/real_pode/transport_cleaner/real_1217.conf \
        source "$REPO/tools/real_pode/transport_cleaner/conf.sh" > /dev/null && profile_got)
  want=$(profile_want $s)
  if [ "$got" = "$want" ]; then echo "통과: 묶음 $s 프로필 검사 ($got)"; else echo "실패: 묶음 $s 프로필 검사 got $got want $want"; fail=1; fi
  sw=$(set_switches $s; CONF=$REPO/results/2026-12-17/real_3robot/hosts.conf PROFILE=$REPO/tools/real_pode/transport_cleaner/real_1217.conf \
       source "$REPO/tools/real_pode/transport_cleaner/conf.sh" > /dev/null && echo "${NAV_PROGRESS_S:-}|${MPPI_REGEN:-}")
  case $s in p) w="3.0|" ;; r) w="|1" ;; esac
  if [ "$sw" = "$w" ]; then echo "통과: 묶음 $s 스위치 ($sw)"; else echo "실패: 묶음 $s 스위치 got $sw want $w"; fail=1; fi
done
exit $fail
