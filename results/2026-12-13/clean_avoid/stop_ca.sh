#!/usr/bin/env bash
# run_ca.sh · run_h4_ca.sh 판 하나를 밖에서 멈춘다(WSL): bash stop_ca.sh <판 폴더>
# 판 폴더 pids.txt(runner · launch · bag · mover · domain)를 읽어 이 차례로 끈다:
#   1 실행기(부모): TERM → 20 s → KILL. 실행기가 먼저 죽어야 판을 다시 띄우거나 자식을 되살리지 않는다
#     (12-11 run_cell.sh는 launch가 일찍 끝나면 다시 띄우고 TERM을 무시했다. 이 실행기는 다시 띄우지 않고 TERM에 자식을 끈다)
#   2 launch 묶음: launch에 INT → 60 s → 묶음 TERM → 5 s → KILL
#   3 bag · mover 묶음: INT → 30 s → TERM → 5 s → KILL
#   4 남은 ros2 bag record · ros2 launch · gz sim 가운데 환경 ROS_DOMAIN_ID가 이 판 도메인인 것: INT → 10 s → KILL
# 이 판 pids.txt에 없는 프로세스와 다른 도메인 프로세스는 건드리지 않는다. 판정은 하지 않는다(판 폴더는 그대로 둔다).
[ -f "${1:-}/pids.txt" ] || { echo "usage: stop_ca.sh <run folder with pids.txt>"; exit 2; }
P=$1/pids.txt
get() { awk -v k="$1" '$1 == k {print $2}' "$P" | tail -n 1; }
alive() { [ -n "$1" ] && kill -0 "$1" 2>/dev/null; }
grp_alive() { [ -n "$1" ] && kill -0 -- "-$1" 2>/dev/null; }
runner=$(get runner); launch=$(get launch); bag=$(get bag); mover=$(get mover); dom=$(get domain)
case $dom in [7-9][0-9]) ;; *) echo "bad domain '$dom' in $P"; exit 2 ;; esac
echo "$(date -Is) stop_ca: runner=$runner launch=$launch bag=$bag mover=$mover domain=$dom" | tee -a "$1/run_meta.txt"
if alive "$runner"; then
  kill -TERM "$runner"
  for _ in $(seq 1 20); do alive "$runner" || break; sleep 1; done
  alive "$runner" && { echo "runner $runner ignored TERM: KILL"; kill -KILL "$runner"; }
fi
if grp_alive "$launch"; then
  kill -INT "$launch" 2>/dev/null
  for _ in $(seq 1 60); do grp_alive "$launch" || break; sleep 1; done
  grp_alive "$launch" && { kill -TERM -- "-$launch"; sleep 5; kill -KILL -- "-$launch" 2>/dev/null; }
fi
for g in $bag $mover; do
  grp_alive "$g" || continue
  kill -INT -- "-$g"
  for _ in $(seq 1 30); do grp_alive "$g" || break; sleep 1; done
  grp_alive "$g" && { kill -TERM -- "-$g"; sleep 5; kill -KILL -- "-$g" 2>/dev/null; }
done
in_domain() {
  local p
  for p in $(pgrep -f "ros2 bag record|ros2 launch|gz sim" 2>/dev/null); do
    tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$dom" && echo "$p"
  done
}
left=$(in_domain)
if [ -n "$left" ]; then
  echo "left in domain $dom: $left" | tee -a "$1/run_meta.txt"
  # shellcheck disable=SC2086
  kill -INT $left 2>/dev/null; sleep 10
  left=$(in_domain)
  # shellcheck disable=SC2086
  [ -n "$left" ] && kill -KILL $left 2>/dev/null
fi
echo "$(date -Is) stop_ca: done, left in domain $dom: $(in_domain | tr '\n' ' ')" | tee -a "$1/run_meta.txt"
