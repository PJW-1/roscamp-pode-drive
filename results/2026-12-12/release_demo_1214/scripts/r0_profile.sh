#!/usr/bin/env bash
# R0 프로필(README 0절): release 트리에서 test_robots.sh · test_fleet.sh(실패 0), 그리고 PROFILE=demo_1214.conf로
# fleet_params.sh의 make_params가 만든 관제 파라미터 사본을 진짜 load_params로 확인(r0_params_check.py). ros2 launch 없음.
# 사용(WSL): r0_profile.sh <release src> <결과 폴더>
# 끝 코드 0 합격, 4 불합격. 결과 폴더: test_robots.{log,rc} · test_fleet.{log,rc} · make_params.log · fleet_params_demo_1214.yaml ·
#   params_check.json · r0_summary.txt
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
SRC=$1 OUT=$2
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
TC=$SRC/tools/real_pode/transport_cleaner
YAML=$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml
[ -d "$TC" ] && [ -f "$YAML" ] || { echo "not a release src: $SRC"; exit 2; }
rm -rf "${OUT:?}"; mkdir -p "$OUT"
# shellcheck disable=SC1091
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
export PYTHONDONTWRITEBYTECODE=1
# 앞뒤 비교 기준: 시연 프로필을 넣기 전 main(demo-profile README). 주지 않으면 두 시험이 앞뒤 비교를 '건너뜀'으로 적어 불합격이 된다
BASE_REV=a3b81e005   # 고정(README 0.7): 환경 값으로 바꾸지 않는다
fail=0
: > "$OUT/r0_summary.txt"
echo "BASE_REV=$BASE_REV" >> "$OUT/r0_summary.txt"
for t in test_robots test_fleet; do
  if [ -f "$TC/$t.sh" ]; then
    (cd "$TC" && BASE_REV=$BASE_REV timeout 1800 nice -n 10 bash "$t.sh") > "$OUT/$t.log" 2>&1; rc=$?
  else
    echo "$t.sh absent" > "$OUT/$t.log"; rc=missing
  fi
  echo "$rc" > "$OUT/$t.rc"
  last=$(grep -E '^실패 [0-9]+$' "$OUT/$t.log" | tail -1)
  skips=$(grep -c '^건너뜀' "$OUT/$t.log")
  # 합격: 끝 코드 0, 마지막 줄 '실패 0', 건너뛴 묶음 없음(test_fleet.sh는 fleet_core를 import하지 못하면 진짜 load_params 칸을 건너뛴다)
  if [ "$rc" = 0 ] && [ "$last" = "실패 0" ] && [ "$skips" = 0 ]; then v=PASS; else v=FAIL; fail=1; fi
  echo "$t $v rc=$rc last='$last' skipped=$skips" >> "$OUT/r0_summary.txt"
done
# 프로필 사본: 사용자 설정 파일(~/.config/iponic/transport_cleaner.conf)이 끼지 않게 빈 CONF를 주고, 시연 스위치 환경 값을 지운다
: > "$OUT/empty.conf"
R0OUT=$OUT   # 아래 서브셸이 OUT(설정 키 이름과 같음)을 지운다
(
  export CONF=$R0OUT/empty.conf PROFILE=$TC/demo_1214.conf
  unset OUT HOSTS CLEANER ROBOTS OUT NAV2FLEET_WS_SETUP CLEAN_MAX_LAPS LOC_TRUST DOCK_FRONT DOCK_MODE ALLOW_DOCK_NODE \
        CLEAN_EDGE_EVERY CLEAN_CORNER_R DOCK_EXIT_REPLAN CLEAN_AVOID FAKE_ARMS NAV_CTL NAV_PLANNER LOCAL_INFLATION CLEANER_NAV CLEANER_PLAN_KEEP
  # shellcheck disable=SC1091
  source "$TC/conf.sh" || exit 2
  # shellcheck disable=SC1091
  source "$TC/fleet_params.sh" || exit 2
  make_params "$YAML" "$R0OUT/fleet_params_demo_1214.yaml" || exit 3
  echo "PARAM_KEYS=$PARAM_KEYS"
  echo "PARAM_NOTE=$PARAM_NOTE"
) > "$OUT/make_params.log" 2>&1
mrc=$?
echo "make_params rc=$mrc $(grep '^PARAM_KEYS=' "$OUT/make_params.log")" >> "$OUT/r0_summary.txt"
if [ "$mrc" = 0 ]; then
  # 진짜 load_params: release 소스의 fleet_core(설치본이 아니라 같은 커밋의 소스)
  PYTHONPATH=$SRC/pc/fleet_core${PYTHONPATH:+:$PYTHONPATH} python3 "$S/r0_params_check.py" "$YAML" \
    "$OUT/fleet_params_demo_1214.yaml" --json "$OUT/params_check.json" > "$OUT/params_check.log" 2>&1
  prc=$?
else
  prc=missing; fail=1
fi
[ "$prc" = 0 ] || fail=1
echo "params_check rc=$prc $(python3 -c 'import json,sys; j=json.load(open(sys.argv[1])); print(j["verdict"], j.get("diff"))' "$OUT/params_check.json" 2>/dev/null)" >> "$OUT/r0_summary.txt"
echo "R0 $([ "$fail" = 0 ] && echo PASS || echo FAIL)" >> "$OUT/r0_summary.txt"
cat "$OUT/r0_summary.txt"
[ "$fail" = 0 ] && exit 0 || exit 4
