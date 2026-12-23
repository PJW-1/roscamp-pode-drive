#!/usr/bin/env bash
# 관제(진짜 central · 브리지 · 실물 팔과 붙는다): TAG=<이름> fleet.sh. Ctrl+C로 끝낸다
# FAKE_SHIP=1이면 출고 팔 arm_ship만 가짜로 함께 켠다(바구니를 실제로 바꾸지 않아도 출고 완료로 남는다. 진짜 Phony와 같이 켜지 않는다)
# 키트의 fleet.sh는 가짜 central을 늘 켜므로 쓰지 않는다. 파라미터는 키트와 같은 함수로 만든다
set -o pipefail
source "$(dirname "$(readlink -f "$0")")/env.sh"
case ${FAKE_SHIP:-0} in 0) fake=(use_fake:=false) ;;
  1) export FAKE_ARMS=arm_ship; fake=(use_fake:=true fake_central:=false bridge_stub:=false fake_robots:=none fake_arms:=arm_ship monitor:=false estop_stub:=false) ;;
  *) echo "bad FAKE_SHIP: 1 또는 비움"; exit 2 ;; esac
# FAKE_ORDER=1: 팔 셋 모두 가짜, 주문은 orders.sh가 따로 넣는다(그 전에는 로봇이 움직이지 않는다). 주행과 도킹만 실물
[ "${FAKE_ORDER:-0}" = 1 ] && { export FAKE_ARMS="arm_left arm_right arm_ship"; FAKE_SHIP=1
  fake=(use_fake:=true fake_central:=false bridge_stub:=false fake_robots:=none "fake_arms:=$FAKE_ARMS" monitor:=false estop_stub:=false ${SOLO:+scenario:=$IT/orders_p3.yaml}); }
source "$KIT/conf.sh" || exit 2
[[ ${TAG:-} =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "TAG=<이름>이 필요하다"; exit 2; }
source "$KIT/fleet_params.sh" || exit 2
names=$(for p in $HOSTS; do printf '%s ' "${p%%=*}"; done); names=$(echo $names)
# SOLO=pode3: 그 로봇만 관제한다(OUT_SIDE=1, 주차는 P-3만). 나머지는 제자리에 서 있어야 한다
[ -z "${SOLO:-}" ] || { [ "$SOLO" = pode3 ] && [ "${OUT_SIDE:-0}" = 1 ] || { echo "SOLO는 pode3과 OUT_SIDE=1에서만"; exit 2; }; names=pode3 CLEANER=; }
params=$OUT/fleet_params_$TAG.yaml rec=$OUT/fleet_$TAG.jsonl
mkdir -p "$OUT"
[ ! -e "$rec" ] && [ ! -e "$params" ] || { echo "$TAG 기록이 이미 있다. TAG를 바꾼다"; exit 1; }
make_params "$IT_REPO/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$params" || { rm -f "$params"; exit 2; }
# 출고 팔 교환 제한 시간(초). 비우면 원래 값
[ -z "${SWAP_TIMEOUT:-}" ] || { sed -i "s/^swap_timeout_s: *[0-9.]*/swap_timeout_s: $SWAP_TIMEOUT/" "$params"; grep -q "^swap_timeout_s: $SWAP_TIMEOUT\b" "$params" || { echo "교환 제한 시간을 못 바꿈"; rm -f "$params"; exit 1; }; echo "교환 제한 시간 $SWAP_TIMEOUT초"; }
it_net || { rm -f "$params"; exit 1; }
python3 -c 'import sys; from fleet_core.common.params import load_params; load_params(sys.argv[1])' "$params" || { rm -f "$params"; exit 1; }
# OUT_SIDE=1: 출고를 북쪽 벽 마커 1번 측면 도킹으로(지도와 도킹 설정 사본을 꼭 함께 쓴다)
case ${OUT_SIDE:-0} in 0) [[ "${MAP_FILE:-} $AMENT_PREFIX_PATH" != *oside* ]] || { echo "출고 측면 지도는 OUT_SIDE=1로만 켠다"; rm -f "$params"; exit 1; } ;;
  1) [[ $DOCK_ARG == dock_node_robots && $PARAM_NOTE == *dock_front=true* ]] || { echo "OUT_SIDE=1은 진짜 도킹 노드와 앞 자리 도킹에서만"; rm -f "$params"; exit 1; }
    MAP_FILE=$IT/fleet_map_v7_oside${SOLO:+_p3}.yaml; export AMENT_PREFIX_PATH=$IT/overlay_oside:$AMENT_PREFIX_PATH PYTHONPATH=$IT/overlay_oside/py:$PYTHONPATH
    [ "$(ros2 pkg prefix pode_dock)" = "$IT/overlay_oside" ] || { echo "출고 측면 도킹 설정을 못 읽음"; rm -f "$params"; exit 1; }
    # 청소는 첫 주문을 본 뒤 CLEAN_DELAY초(기본 5) 지나 시작한다. 비우면 예전처럼 바로
    if [ -n "${CLEAN_DELAY-5}" ]; then
      sed -i 's/^clean_wait_first_order: *false/clean_wait_first_order: true/' "$params"; echo "clean_order_delay_s: ${CLEAN_DELAY-5}" >> "$params"
      python3 -c 'import sys; from fleet_core.common.params import load_params; p = load_params(sys.argv[1]); assert p.clean_wait_first_order; print("첫 주문 뒤 청소 시작까지", p.clean_order_delay_s, "초")' "$params" || { rm -f "$params"; exit 1; }
    fi ;;
  *) echo "bad OUT_SIDE: 1 또는 비움"; rm -f "$params"; exit 2 ;; esac
# 도킹 영상 시각 기록(동작은 같음). CAMERA_LOST가 어디서 늦는지 본다
export PODE_DOCK_DIAG_FILE=$IT/runs/dockdiag_$TAG
cmd=(ros2 launch iponic_bringup pc.launch.py "${fake[@]}" use_sim_clock:=false
  robots:="$names" ${CLEANER:+cleaners:="$CLEANER"} map_file:="${MAP_FILE:-v7}" "$DOCK_ARG":="$names" params_file:="$params" record:="$rec")
echo "$(date +%T) $TAG commit $(git -C "$IT_REPO" rev-parse --short HEAD) domain $ROS_DOMAIN_ID 서버 ${ROS_DISCOVERY_SERVER:-없음} $PARAM_NOTE" | tee -a "$OUT/run_$TAG.log"
printf '%q ' "${cmd[@]}" | tee -a "$OUT/run_$TAG.log"; echo
if [ "${FAKE_SHIP:-0}" = 1 ] && [ "${DRY:-}" != 1 ]; then
  # 조회가 실패하면 없는 것으로 보지 않고 멈춘다
  for a in $FAKE_ARMS; do
    out=$(timeout 15 env ROS_SUPER_CLIENT=TRUE ros2 topic info --no-daemon --spin-time 4 /$a/state 2>&1)
    case $out in
      *"Publisher count: 0"*|*"nknown topic"*) ;;
      *) echo "진짜 $a이(가) 이미 떠 있거나 확인하지 못함: 가짜를 켜지 않음 (${out:-답 없음})"; rm -f "$params"; exit 1 ;;
    esac
  done
fi
[ "${DRY:-}" = 1 ] && { rm -f "$params"; exit 0; }
"${cmd[@]}" 2>&1 | tee -a "$OUT/run_$TAG.log"
