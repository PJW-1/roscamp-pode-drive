#!/usr/bin/env bash
# 주문 판의 PC 관제를 띄운다(11-26 급행 판과 같은 인자: 로봇만 실물, central · 팔 가짜, 도킹은 PC 대역)
#   TAG=1202_ts_order order.sh [시나리오 yaml]     # 띄운 뒤 20 s에 첫 주문이 들어가 로봇이 움직인다. Ctrl+C로 끝낸다
set -o pipefail
TAG=${TAG:?TAG가 필요하다}
source "$(dirname "$(readlink -f "$0")")/common.sh"
SC=${1:-$REPO/results/2026-11-26/scenario/real_one_order_pode2.yaml}
[ -f "$SC" ] || die "시나리오 파일이 없다: $SC"
# pc · interfaces · fake_robots · bringup은 a8b1b65a와 main b74b9911이 같다(git diff 없음). RL 시험 때 빌드한 것을 쓴다
WS=$HOME/ros2camp/rl_real_ws_1202
[ -f "$WS/install/setup.bash" ] || die "PC 작업공간이 없다: $WS"
[ ! -e "$runs/fleet_$TAG.jsonl" ] || die "$runs/fleet_$TAG.jsonl이 이미 있다. TAG를 바꾼다"
# 관제는 SUPER 없이 읽는다(pc_env.sh 머리말). 작업공간은 이 브랜치로 빌드한 것을 쓴다
NAV2FLEET_WS_SETUP="$WS/install/setup.bash" source "$REPO/tools/real_pode/pc_env.sh" || die "pc_env.sh"
say "== $TAG 관제 시작: $(basename "$SC")"
exec ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false \
  fake_robots:=none robots:="$NS" map_file:=v7 scenario:="$SC" monitor:=false \
  dock_wait_robots:="$NS" record:="$runs/fleet_$TAG.jsonl" result_dir:="$runs/result_$TAG"
