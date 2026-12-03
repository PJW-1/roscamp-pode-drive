#!/usr/bin/env bash
# PC 관제: 로봇 pode2 하나, 청소 역할, v7, 판 1과 같은 줄 + 가장자리 한 바퀴, 한 바퀴 뒤 집에 선다
#   TAG=1204_fw_off1 fleet.sh      # 판 스위치(board.sh)를 먼저 띄운다. CLEAN_LAPS_END 뒤 Ctrl+C로 끝낸다
set -o pipefail
TAG=${TAG:?TAG가 필요하다}
source "$(dirname "$(readlink -f "$0")")/common.sh"
[ -f "$WS/install/setup.bash" ] || die "PC 작업공간이 없다: $WS"
[ ! -e "$runs/fleet_$TAG.jsonl" ] || die "$runs/fleet_$TAG.jsonl이 이미 있다. TAG를 바꾼다"
src="$REPO/pc/fleet_core/fleet_core/data/fleet_params.yaml"
params="$runs/fleet_params_$TAG.yaml"
# 기본 파일에서 세 줄만 바꾼다: 판 1의 두 줄(한 바퀴 뒤 집, 첫 판 스위치 전 출발 안 함) + 가장자리 한 바퀴
sed -E -e 's/^clean_max_laps: 0( |$)/clean_max_laps: 1\1/' \
  -e 's/^clean_wait_run_mode: false( |$)/clean_wait_run_mode: true\1/' \
  -e 's/^clean_edge_every: 0( |$)/clean_edge_every: 1\1/' "$src" > "$params"
[ "$(diff "$src" "$params" | grep -c '^>')" = 3 ] || die "params 만들기 실패: $params"
# 판 스위치가 하나만 STOP을 내고 있어야 띄운다(cleaner_solo의 관문 그대로)
( pcenv > /dev/null && source "$REPO/results/2026-12-03/cleaner_solo/scripts/gate.sh" && board_is_stop ) \
  || die "판 스위치 관문"
pcenv_fleet || die "pc_env.sh"
python3 - "$params" <<'PY' || die "params 확인 실패: $params"
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
base, mine = asdict(load_params()), asdict(load_params(sys.argv[1]))
diff = {k for k in base if base[k] != mine[k]}
assert diff == {"clean_max_laps", "clean_wait_run_mode", "clean_edge_every"}, diff
assert mine["clean_max_laps"] == 1 and mine["clean_wait_run_mode"] is True and mine["clean_edge_every"] == 1
PY
say "== $TAG 관제 시작 (commit $(git -C "$REPO" rev-parse --short HEAD), params $params)"
exec ros2 launch iponic_bringup pc.launch.py use_fake:=false robots:="$NS" cleaners:="$NS" \
  map_file:=v7 params_file:="$params" record:="$runs/fleet_$TAG.jsonl"
