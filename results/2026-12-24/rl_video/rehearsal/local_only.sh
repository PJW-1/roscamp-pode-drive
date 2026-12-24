#!/usr/bin/env bash
# 예행 동안 도메인 76의 프로그램이 모두 LOCALHOST인지 1초마다 본다. 결과는 $RLV_TMP/data/local_only.txt
o=$RLV_TMP/data/local_only.txt; mkdir -p "${o%/*}"; declare -A seen; bad=0; : > "$o"
trap 'echo "본 프로그램 ${#seen[@]}개, LOCALHOST가 아닌 것 $bad개" >> "$o"; exit' TERM INT
while :; do
  for p in /proc/[0-9]*; do
    c=$(tr '\0' ' ' 2> /dev/null < "$p/cmdline" | cut -c1-150)
    case $c in *component_container*|*--ros-args*|*"ros2 "*|*go.py*|*where.py*|*place.py*) ;; *) continue ;; esac
    [ -z "${seen["$p $c"]:-}" ] || continue
    e=$(tr '\0' '\n' 2> /dev/null < "$p/environ") 2> /dev/null || continue
    grep -qx ROS_DOMAIN_ID=76 <<< "$e" || continue
    seen["$p $c"]=1
    grep -qx ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST <<< "$e" || { bad=$((bad + 1)); echo "아님: $c" >> "$o"; }
  done; sleep 1
done
