#!/usr/bin/env bash
# 로봇을 손으로 자리에 놓은 뒤 관제만 다시: again.sh <새 TAG> [관제 창 id]. 관제를 내리고, 위치를 넣고, 스캔으로 확인되면 켠다
source "$(dirname "$(readlink -f "$0")")/env.sh"; cd "$IT" || exit 1
T=${1:?새 TAG} W=${2:-w2:p44} H=${HERDR_BIN_PATH:-herdr}
# 가짜 주문이면 central이 아직 없어 배차가 열리지 않는다: 도킹 서버 셋이 뜨면 준비로 본다
ok='dispatch opens'; [ "${FAKE_ORDER:-0}" = 1 ] && ok='dock_server for pode.*'
[ ! -e "runs/run_$T.log" ] || { echo "$T 기록이 이미 있다"; exit 1; }
up() { pgrep -f 'iponic_bringup pc.launch.py|fleet_manager_node' > /dev/null; }
up && "$H" pane send-keys "$W" C-c; for _ in $(seq 20); do up || break; sleep 1; done
up && { echo "관제가 안 내려감"; exit 1; }; echo "관제 내려감 $(date +%T)"
it_net || exit 1; export ROS_SUPER_CLIENT=TRUE
[ "${NO_ESTOP:-0}" = 1 ] || python3 estop_check.py || exit 1
set_pose() { for _ in 1 2 3; do r=$(python3 "$IT_REPO/tools/real_pode/place_pose.py" "$1" "$2" 2>&1) && break; done; echo "$1 $2: $(tail -1 <<< "$r")"; }
# 지금 위치가 이미 맞으면 건드리지 않는다
python3 place_check.py 2> /dev/null; c=$?
[ $c -le 1 ] || { echo "자리 확인 실패: 제자리에 없는 로봇이 있어 켜지 않음 $(date +%T)"; exit 1; }
[ $c = 0 ] || { set_pose pode1 P-2 & set_pose pode2 P-1 & set_pose pode3 P-3 & wait; }
[ $c = 0 ] || python3 place_check.py 2> /dev/null || { echo "자리 확인 실패: 관제를 켜지 않음 $(date +%T)"; exit 1; }
"$H" pane rename "$W" "관제 $T" > /dev/null; "$H" pane run "$W" "FAKE_SHIP=${FAKE_SHIP:-0} FAKE_ORDER=${FAKE_ORDER:-0} OUT_SIDE=${OUT_SIDE:-0} SOLO=${SOLO:-} MAP_FILE=$(printf %q "${MAP_FILE:-v7}") TAG=$T ./fleet.sh"
timeout 60 bash -c "until grep -qE '$ok|died|Traceback' runs/run_$T.log 2> /dev/null; do sleep 0.5; done"; sleep 2; date +%T
sed 's/\x1b\[[0-9;]*m//g' "runs/run_$T.log" | grep -E 'fleet_manager\]|died|Traceback' | cut -c1-200 | tail -10
# 도킹 서버 셋이 모두 떴고 죽은 노드가 없어야 준비로 본다
! grep -qE 'process has died|Traceback' "runs/run_$T.log" || { echo "죽은 노드가 있다"; exit 1; }
want=3; [ -z "${SOLO:-}" ] || want=1
[ "${FAKE_ORDER:-0}" != 1 ] || { for _ in $(seq 20); do n=$(grep -oE 'dock_server for pode[1-3]' "runs/run_$T.log" | sort -u | wc -l); [ "$n" = $want ] && break; sleep 1; done; [ "$n" = $want ] || { echo "도킹 서버가 $n대뿐"; exit 1; }; }
grep -qE "$ok" "runs/run_$T.log"
