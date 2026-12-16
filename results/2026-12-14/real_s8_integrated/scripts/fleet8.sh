#!/usr/bin/env bash
# 8단계 관제: 팀 키트 fleet.sh와 같은 launch 인자. fleet_core만 test/integrated-1214(덧씌운 설치)로 띄운다.
# params = 덧씌운 fleet_core 기본 params에 키트 make_params(시연 프로필 + env8 스위치)를 쓰고, clean_route_legs · clean_skip_parked를 켠다(① clean_wait_near_m 0)
set -o pipefail
source ~/real_1214/step8/env8.sh || exit 1
source ~/real_1214/step8/install_it/setup.bash || exit 1
TAG=${TAG:?}
source "$K/conf.sh" || exit 1
source "$K/fleet_params.sh" || exit 1
die() { echo "멈춤: $*"; exit 1; }
W=~/ros2camp/wt/integrated-1214; C=${IT_COMMIT:?IT_COMMIT}   # 판 전에 정한 test/integrated-1214 커밋
git -C $W diff --quiet $C -- pc/fleet_core || die "작업 폴더 fleet_core가 $C와 다르다"
[ -z "$(git -C $W status --porcelain --ignored -- pc/fleet_core | grep -v __pycache__)" ] || die "작업 폴더 fleet_core에 커밋 밖 파일이 있다"
diff -rq -x __pycache__ -x '*.md' $W/pc/fleet_core/fleet_core $S8/install_it/fleet_core/lib/python3.12/site-packages/fleet_core || die "설치된 fleet_core가 $C와 다르다"
OUT=~/iponic_runs/transport_cleaner; P=$OUT/fleet_params_$TAG.yaml
[ -e "$P" ] && die "$P가 이미 있다. TAG를 바꾼다"
src=$W/pc/fleet_core/fleet_core/data/fleet_params.yaml
tmp=$(mktemp "$OUT/.fleet_params_$TAG.XXXXXX") || die "임시 파일"
make_params "$src" "$tmp" || { rm -f "$tmp"; die "make_params 거절"; }
sed -i -E -e 's/^clean_route_legs: *false( |$)/clean_route_legs: true\1/' -e 's/^clean_skip_parked: *false( |$)/clean_skip_parked: true\1/' "$tmp"
python3 - "$src" "$tmp" $PARAM_KEYS <<'PY' || { rm -f "$tmp"; die "params 확인 실패"; }
import sys, fleet_core
from dataclasses import asdict
from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
assert fleet_core.__file__.startswith("/home/ane/real_1214/step8/install_it/"), fleet_core.__file__
a, b = asdict(load_params(sys.argv[1])), asdict(load_params(sys.argv[2]))
want = dict(kv.split("=", 1) for kv in sys.argv[3:])
want.update(clean_route_legs="true", clean_skip_parked="true")
diff = {k for k in a if a[k] != b[k]}
assert diff <= set(want), diff
for k, v in want.items():
    got = b[k]
    assert got == ((v == "true") if isinstance(got, bool) else type(got)(v)), (k, got, v)
assert b["clean_wait_near_m"] == 0.0 and b["clean_home_dock"] is True and b["dock_front"] is True and b["clean_max_laps"] == 2
m = load_fleet_map("v7")
assert m.node_pose("O_OUT") == (0.20, 0.64) and tuple(m.edge("O", "O_OUT").points[1]) == (0.20, 0.854), "O 출발 2 cm가 아니다"
assert m.dock_ids["O"] == "OUTBOUND"
print("fleet_core", fleet_core.__file__)
print("기본과 다른 키", sorted(diff), "| clean_wait_near_m", b["clean_wait_near_m"])
PY
( set -C; : > "$OUT/fleet_$TAG.jsonl" ) 2>/dev/null || { rm -f "$tmp"; die "fleet_$TAG.jsonl이 이미 있다"; }
mv -f "$tmp" "$P" || die "params 옮기기"
echo "== $(date +%T) 관제 $TAG (fleet_core $C 덧씌움, $PARAM_NOTE + clean_route_legs · clean_skip_parked, 로봇 NAV_CTL $NAV_CTL, domain $ROS_DOMAIN_ID)"
exec ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false fake_robots:=none \
  robots:="pode2 pode3" cleaners:=pode2 map_file:=v7 scenario:=real_three_orders monitor:=false \
  "$DOCK_ARG":="pode2 pode3" params_file:="$P" record:="$OUT/fleet_$TAG.jsonl" \
  result_dir:="$OUT/result_$TAG"
