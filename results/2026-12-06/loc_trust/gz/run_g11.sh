#!/usr/bin/env bash
# G11 시작 자리 확인 Gazebo 판(판 전 기준 docs/loc_trust_gz_criteria_2026-12-06.md). 이 PC(WSL)용, headless.
# 사용: bash run_g11.sh <판 폴더 뿌리> [경우 이름 ...]   (경우를 주지 않으면 기준 2절 순서 전부)
# 판마다 launch 한 번(fleet:=false: 관제를 띄우지 않고 로봇 셋이 IDLE이 될 때까지만). 240 s 뒤 INT로 끝낸다.
# 무거운 실행 잠금은 부르는 쪽(사슬)이 쥔다. BUILD_DIR(기본 ~/gg_build/w6-locwatch), DOMAIN(기본 86).
R=${1:?run root}; shift
BUILD_DIR=${BUILD_DIR:-$HOME/gg_build/w6-locwatch}
export ROS_DOMAIN_ID=${DOMAIN:-86}
set +u; source "$BUILD_DIR/install/setup.bash"
BASE="layout:=v7 fleet:=false monitor:=false gui:=false rviz:=none fsm_loc_trust:=true"
declare -A EXTRA=(
  [a1]="" [a2]="" [a3]=""
  [b1]="amcl_start_offset:=pode3:0.26,0,0" [b2]="amcl_start_offset:=pode3:0.26,0,0"
  [bb1]="amcl_start_offset:=pode2:-0.26,0,0" [bb2]="amcl_start_offset:=pode2:-0.26,0,0"
  [c10a]="amcl_start_offset:=pode1:0,0,10" [c10b]="amcl_start_offset:=pode1:0,0,-10"
  [c20]="amcl_start_offset:=pode1:0,0,20" [c30]="amcl_start_offset:=pode1:0,0,-30"
  [d1]="fsm_loc_trust_recover:=false amcl_start_offset:=pode3:0.26,0,0"
)
ORDER="a1 b1 bb1 c10a c20 a2 b2 bb2 c10b c30 a3 d1"
[ $# -gt 0 ] && ORDER="$*"
mkdir -p "$R"
for n in $ORDER; do
  c=${n%_r}   # 버린 판을 다시 돌 때는 이름 끝에 _r(기준 3절): 경우 인자는 원래 판과 같다
  [ -n "${EXTRA[$c]+x}" ] || { echo "unknown case $n"; exit 2; }
  out=$R/$n
  [ -e "$out" ] && { echo "$(date +%T) skip $n (exists)"; continue; }
  mkdir -p "$out"
  echo "$BASE ${EXTRA[$c]}" > "$out/args.txt"
  echo "$(date +%T) start $n: ${EXTRA[$c]}"
  # shellcheck disable=SC2086
  setsid timeout -s INT -k 30 240 ros2 launch fleet_gz_sim gz.launch.py $BASE ${EXTRA[$c]} > "$out/launch.log" 2>&1
  echo "$(date +%T) end $n rc=$?"
  pkill -f "gz sim" 2>/dev/null; sleep 5
done
