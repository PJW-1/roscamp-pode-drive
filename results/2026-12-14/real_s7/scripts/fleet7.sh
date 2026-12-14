#!/usr/bin/env bash
# 7단계(세 대, clean_route_legs 켬 + O 출발 2 cm + 청소 고침 ② clean_skip_parked 켬): 관제만 feat/clean-wait-holder-2026-12-14 d2c7a43f의 fleet_core(덧씌운 설치)로 띄운다.
# params는 3단계 키트가 만든 시연 프로필 params에 clean_route_legs: true · clean_skip_parked: true 두 줄만 더한다(① clean_wait_near_m은 끔). 인자는 키트 fleet.sh와 같다
set -o pipefail
source ~/real_1214/step7/env7.sh || exit 1          # c-1214-pc, pc_env(SUPER), HOSTS, TAG, NAV_CTL
source ~/ros2camp/wt/c-1214-pc/tools/real_pode/pc_env.sh || exit 1   # 관제는 SUPER 없이
source ~/real_1214/step7/install_cw/setup.bash || exit 1
OUT=~/iponic_runs/transport_cleaner
BASE=$OUT/fleet_params_1214_s3.yaml; P=$OUT/fleet_params_$TAG.yaml
# 3단계 params(12:58:48에 만들어짐) 그대로인지
echo "9fe919fea4fcae09eca4854b534ffb9c02c0a799ed3e7ef84c437688744bd95d  $BASE" | sha256sum -c --quiet || { echo "멈춤: 3단계 params가 바뀌었다"; exit 1; }
# 덧씌운 fleet_core가 d2c7a43f 내용 그대로인지(작업 폴더가 그 커밋과 같고, 설치본이 작업 폴더와 같다)
W=~/ros2camp/wt/clean-wait-1214
git -C $W diff --quiet d2c7a43f3 -- pc/fleet_core || { echo "멈춤: 작업 폴더 fleet_core가 d2c7a43f와 다르다"; exit 1; }
[ -z "$(git -C $W status --porcelain --ignored -- pc/fleet_core | grep -v __pycache__)" ] || { echo "멈춤: 작업 폴더 fleet_core에 커밋 밖 파일이 있다"; exit 1; }
diff -rq -x __pycache__ -x '*.md' $W/pc/fleet_core/fleet_core ~/real_1214/step7/install_cw/fleet_core/lib/python3.12/site-packages/fleet_core \
  || { echo "멈춤: 설치된 fleet_core가 d2c7a43f와 다르다"; exit 1; }
[ -e "$P" ] && { echo "멈춤: $P가 이미 있다. TAG를 바꾼다"; exit 1; }
{ cat "$BASE" && echo "clean_route_legs: true        # 12-14: 청소 로봇 집 다리를 노드 길 + Nav2 goal로" \
  && echo "clean_skip_parked: true       # 12-14 7단계: 주차한 운반 로봇이 쥔 줄은 기다리지 않고 이번 바퀴에서 넘긴다"; } > "$P" \
  || { rm -f "$P"; echo "멈춤: params를 못 만듦"; exit 1; }
python3 - "$BASE" "$P" <<'PY' || { rm -f "$P"; echo "멈춤: params 확인 실패"; exit 1; }
import sys, fleet_core
from dataclasses import asdict
from fleet_core.common.params import load_params
a, b = asdict(load_params(sys.argv[1])), asdict(load_params(sys.argv[2]))
diff = {k for k in a if a[k] != b[k]}
print("fleet_core", fleet_core.__file__, "| 3단계 params와 다른 키", sorted(diff))
assert diff == {"clean_route_legs", "clean_skip_parked"} and b["clean_route_legs"] is True and b["clean_skip_parked"] is True
assert b["clean_wait_near_m"] == 0.0, "① 스위치가 켜져 있다"
assert fleet_core.__file__.startswith("/home/ane/real_1214/step7/install_cw/"), "덧씌운 fleet_core가 아니다"
from fleet_core.fleet_map.fleet_map import load_fleet_map
m = load_fleet_map("v7")
assert m.node_pose("O_OUT") == (0.20, 0.64) and tuple(m.edge("O", "O_OUT").points[1]) == (0.20, 0.854), "O 출발 2 cm가 아니다"
print("O_OUT", m.node_pose("O_OUT"), "out_out", m.edge("O", "O_OUT").points)
PY
( set -C; : > "$OUT/fleet_$TAG.jsonl" ) 2>/dev/null || { rm -f "$P"; echo "멈춤: fleet_$TAG.jsonl이 이미 있다"; exit 1; }
echo "== $(date +%T) 관제 $TAG (fleet_core d2c7a43f 덧씌움, clean_skip_parked 켬, 로봇 NAV_CTL $NAV_CTL, 로봇 $(echo ${HOSTS} | sed 's/=[^ ]*//g'), domain $ROS_DOMAIN_ID)"
exec ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false fake_robots:=none \
  robots:="pode2 pode1 pode3" cleaners:=pode2 map_file:=v7 scenario:=real_three_orders monitor:=false \
  dock_wait_robots:="pode2 pode1 pode3" params_file:="$P" record:="$OUT/fleet_$TAG.jsonl" \
  result_dir:="$OUT/result_$TAG"
