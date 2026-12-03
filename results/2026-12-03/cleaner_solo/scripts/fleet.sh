#!/usr/bin/env bash
# 청소 혼자 판의 PC 관제: 로봇 pode2 하나, 청소 역할, v7, 한 바퀴 뒤 집에 선다(clean_max_laps 1)
#   TAG=1203_clean_r1 fleet.sh      # 판 스위치(board.sh)를 먼저 띄운다. Ctrl+C로 끝낸다
set -o pipefail
TAG=${TAG:?TAG가 필요하다}
source "$(dirname "$(readlink -f "$0")")/common.sh"
[ ! -e "$runs/fleet_$TAG.jsonl" ] || die "$runs/fleet_$TAG.jsonl이 이미 있다. TAG를 바꾼다"
src="$REPO/pc/fleet_core/fleet_core/data/fleet_params.yaml"
params="$runs/fleet_params_$TAG.yaml"
# 기본 파일에서 두 줄만 바꾼다: 한 바퀴 뒤 집에 섬, 첫 판 스위치 전에는 출발하지 않음
sed -E -e 's/^clean_max_laps: 0( |$)/clean_max_laps: 1\1/' \
  -e 's/^clean_wait_run_mode: false( |$)/clean_wait_run_mode: true\1/' "$src" > "$params"
[ "$(diff "$src" "$params" | grep -c '^>')" = 2 ] && grep -q '^clean_max_laps: 1' "$params" \
  && grep -q '^clean_wait_run_mode: true' "$params" || die "params 만들기 실패: $params"
# 판 스위치가 하나만 STOP을 내고 있어야 띄운다(새 관제가 바로 출발하거나 남은 스위치가 RUN을 섞지 않게)
( SUPER=1 NAV2FLEET_WS_SETUP="$WS/install/setup.bash" source "$REPO/tools/real_pode/pc_env.sh" > /dev/null \
  && source "$here/gate.sh" && board_is_stop ) || die "판 스위치 관문"
pcenv || die "pc_env.sh"
python3 - "$params" <<'PY' || die "params 확인 실패: $params"
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
base, mine = asdict(load_params()), asdict(load_params(sys.argv[1]))
diff = {k for k in base if base[k] != mine[k]}
assert diff == {"clean_max_laps", "clean_wait_run_mode"}, diff
assert mine["clean_max_laps"] == 1 and mine["clean_wait_run_mode"] is True and mine["clean_edge_every"] == 0
PY
say "== $TAG 관제 시작 (commit $(git -C "$REPO" rev-parse --short HEAD), params $params)"
exec ros2 launch iponic_bringup pc.launch.py use_fake:=false robots:="$NS" cleaners:="$NS" \
  map_file:=v7 params_file:="$params" record:="$runs/fleet_$TAG.jsonl"
