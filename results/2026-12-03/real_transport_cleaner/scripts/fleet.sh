#!/usr/bin/env bash
# 판 B의 PC 관제: 운반 pode1 · pode3 + 청소 pode2, v7, 가짜 central · 팔(real_three_orders 주문 4건),
# 도킹은 PC 대역이 세 대 모두 받는다(로봇은 모두 DOCK_STUB=1, 청소 로봇도 도킹 서버가 보여야 관제가 보고를 받는다). 청소는 한 바퀴 뒤 집 P-1에 선다(clean_max_laps 1, 판 1과 같음)
#   TAG=1203_tc_b1 fleet.sh      # 로봇 셋의 start.sh가 뜬 뒤. Ctrl+C로 끝낸다
set -o pipefail
TAG=${TAG:?TAG가 필요하다}
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
here=$(dirname "$(readlink -f "$0")")
base=$(dirname "$here")
REPO=$(git -C "$here" rev-parse --show-toplevel)
WS=${WS:-$HOME/gg_build/real-tc}
runs="$base/runs"
mkdir -p "$runs"
say() { echo "$(date +%T) $*" | tee -a "$runs/run_$TAG.log"; }
die() { say "멈춤: $*"; exit 1; }
[ -f "$WS/install/setup.bash" ] || die "PC 작업공간이 없다: $WS"
[ ! -e "$runs/fleet_$TAG.jsonl" ] || die "$runs/fleet_$TAG.jsonl이 이미 있다. TAG를 바꾼다"
src="$REPO/pc/fleet_core/fleet_core/data/fleet_params.yaml"
params="$runs/fleet_params_$TAG.yaml"
# 기본 파일에서 한 줄만 바꾼다: 한 바퀴 뒤 집에 섬
sed -E -e 's/^clean_max_laps: 0( |$)/clean_max_laps: 1\1/' "$src" > "$params"
[ "$(diff "$src" "$params" | grep -c '^>')" = 1 ] && grep -q '^clean_max_laps: 1' "$params" \
  || die "params 만들기 실패: $params"
NAV2FLEET_WS_SETUP="$WS/install/setup.bash" source "$REPO/tools/real_pode/pc_env.sh" || die "pc_env.sh"
python3 - "$params" <<'PY' || die "params 확인 실패: $params"
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
base, mine = asdict(load_params()), asdict(load_params(sys.argv[1]))
diff = {k for k in base if base[k] != mine[k]}
assert diff == {"clean_max_laps"}, diff
assert mine["clean_max_laps"] == 1 and mine["clean_edge_every"] == 0 and mine["clean_band_from_plan"] is True
PY
# 같은 TAG로 동시에 띄워도 앞 기록을 덮지 않게 기록 파일을 여기서 하나만 만든다(set -C)
( set -C; : > "$runs/fleet_$TAG.jsonl" ) 2>/dev/null || die "$runs/fleet_$TAG.jsonl이 이미 있다. TAG를 바꾼다"
say "== $TAG 관제 시작 (commit $(git -C "$REPO" rev-parse --short HEAD), params $params, domain $ROS_DOMAIN_ID)"
exec ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false fake_robots:=none \
  robots:="pode1 pode2 pode3" cleaners:=pode2 map_file:=v7 scenario:=real_three_orders monitor:=false \
  dock_wait_robots:="pode1 pode2 pode3" params_file:="$params" record:="$runs/fleet_$TAG.jsonl" \
  result_dir:="$runs/result_$TAG"
