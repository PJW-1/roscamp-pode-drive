#!/usr/bin/env bash
# 운반 2 + 청소 1 실물 판의 PC 관제(안내: README.md): v7, 가짜 central · 팔(real_three_orders 주문 4건),
# 도킹은 PC 대역이 세 대 모두 받는다(로봇은 모두 DOCK_STUB=1. 청소 로봇도 도킹 서버가 보여야 관제가 보고를 받는다)
#   TAG=1204_tc_1 fleet.sh      # robots.sh start로 로봇 셋이 뜬 뒤. Ctrl+C로 끝낸다
# 설정(conf.sh가 읽는다): HOSTS 또는 ROBOTS(로봇 셋 또는 둘), CLEANER(기본 pode2, none이면 모두 운반 로봇), CLEAN_MAX_LAPS(기본 1), OUT, NAV2FLEET_WS_SETUP
#   SCENARIO=<파일>이면 주문을 그 시나리오 파일에서 읽는다(저장소 맨 위에서의 경로 또는 절대 경로. 비면 real_three_orders)
#   VISION_LINK=1이면 로봇마다 카메라 받기 + 검출 노드도 띄운다(vision.sh, 기록 vision_<TAG>.log). 관제가 끝나면 같이 끝난다
#   시연 스위치(비면 지금 동작, 뜻은 fleet_params.sh): DOCK_FRONT, DOCK_MODE, ALLOW_DOCK_NODE, CLEAN_CORNER_R, FAKE_ARMS
set -o pipefail
here=$(dirname "$(readlink -f "$0")")
source "$here/conf.sh" || exit 2
# TAG는 설정 · 프로필을 읽은 뒤에 확인한다(명령행 TAG가 앞선다)
TAG=${TAG:?TAG가 필요하다}
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
source "$here/fleet_params.sh" || exit 2
source "$here/agent_env.sh" || exit 2
REPO=$(git -C "$here" rev-parse --show-toplevel)
[ "${AGENT_RECOVERY:-}" != 1 ] || AGENT_ENV_DIR=${AGENT_ENV_DIR:-$REPO}   # .env는 저장소 맨 위에 둔다(관제를 띄운 폴더와 상관없이)
runs=${OUT:-$HOME/iponic_runs/transport_cleaner}
mkdir -p "$runs" || { echo "기록 폴더를 못 만듦: $runs"; exit 1; }
say() { echo "$(date +%T) $*" | tee -a "$runs/run_$TAG.log"; }
die() { say "멈춤: $*"; exit 1; }
# 로봇 이름: ROBOTS가 없으면 HOSTS에 적은 이름
names=${ROBOTS:-$(for pair in ${HOSTS:-}; do printf '%s ' "${pair%%=*}"; done)}
names=$(echo $names)
cleaner=${CLEANER:-pode2}
[[ $names =~ ^pode[0-9]+\ pode[0-9]+(\ pode[0-9]+)?$ ]] || die "로봇 둘 또는 셋이 필요하다(HOSTS 또는 ROBOTS): '$names'"
[ "$(tr ' ' '\n' <<< "$names" | sort -u | wc -l)" = "$(wc -w <<< "$names")" ] || die "같은 로봇 이름이 두 번 있다: '$names'"
[ "$cleaner" = none ] || [[ " $names " == *" $cleaner "* ]] || die "CLEANER($cleaner)가 로봇 목록($names)에 없다"
cleaners=(); [ "$cleaner" = none ] || cleaners=(cleaners:="$cleaner")   # ros2 launch는 값이 빈 인자를 받지 않는다
scenario=real_three_orders
if [ -n "${SCENARIO:-}" ]; then
  case $SCENARIO in /*) scenario=$SCENARIO ;; *) scenario=$REPO/$SCENARIO ;; esac
  [ -f "$scenario" ] || die "SCENARIO 파일이 없다: $scenario"
fi
case ${VISION_LINK:-} in ''|0|1) ;; *) die "bad VISION_LINK: $VISION_LINK (0|1)" ;; esac
src="$REPO/pc/fleet_core/fleet_core/data/fleet_params.yaml"
params="$runs/fleet_params_$TAG.yaml"
# 기본 파일에서 정한 키의 줄만 바꾼 사본을 임시로 만들고 모든 확인을 지난 뒤에만 기록 파일 · params를 만든다
# (어느 확인이 거절해도 기록 · params가 남지 않아 같은 TAG로 다시 띄울 수 있다)
tmp=$(mktemp "$runs/.fleet_params_$TAG.XXXXXX") || die "임시 파일을 못 만듦"
make_params "$src" "$tmp" || { rm -f "$tmp"; die "params 거절 또는 만들기 실패(위 이유)"; }
source "$REPO/tools/real_pode/pc_env.sh" || { rm -f "$tmp"; die "pc_env.sh"; }
agent_ready "${AGENT_ENV_DIR:-}" || { rm -f "$tmp"; die "AGENT_RECOVERY=1인데 에이전트를 띄울 수 없다(위 이유)"; }
if [ "${VISION_LINK:-}" = 1 ]; then
  export VISION_PYTHON   # 설정 파일에서 읽은 값도 vision.sh에 넘긴다
  "$here/vision.sh" check $names || { rm -f "$tmp"; die "VISION_LINK=1인데 검출을 띄울 수 없다(위 이유)"; }
fi
# 읽어서 확인: 팀 기본값과 다른 키는 바꾼 키뿐이고, 바꾼 키는 요청한 값이다
python3 - "$tmp" $PARAM_KEYS <<'PY' || { rm -f "$tmp"; die "params 확인 실패(위 이유)"; }
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
base, mine = asdict(load_params()), asdict(load_params(sys.argv[1]))
want = dict(kv.split("=", 1) for kv in sys.argv[2:])
diff = {k for k in base if base[k] != mine[k]}
assert diff <= set(want), diff
for k, v in want.items():
    got = mine[k]
    exp = (v == "true") if isinstance(got, bool) else type(got)(v.strip('"'))  # 글 값은 따옴표를 붙여 썼다
    assert got == exp, (k, got, v)
PY
# 같은 TAG로 동시에 띄워도 앞 판의 기록 · 파라미터를 덮지 않게, 기록 파일을 먼저 이 실행만 만든다(set -C)
( set -C; : > "$runs/fleet_$TAG.jsonl" ) 2>/dev/null || { rm -f "$tmp"; die "$runs/fleet_$TAG.jsonl이 이미 있다. TAG를 바꾼다"; }
mv -f "$tmp" "$params" || { rm -f "$tmp" "$runs/fleet_$TAG.jsonl"; die "params 옮기기 실패: $params"; }
arms=()
[ -n "$ARMS_ARG" ] && arms=(fake_arms:="$ARMS_ARG")
say "== $TAG 관제 시작 (commit $(git -C "$REPO" rev-parse --short HEAD), 로봇 $names, 청소 $cleaner, params $params, domain $ROS_DOMAIN_ID, $PARAM_NOTE)"
if [ "${VISION_LINK:-}" = 1 ]; then
  say "검출 노드도 띄운다: $runs/vision_$TAG.log (로봇마다 camera_tx.sh 송출이 켜져 있어야 한다)"
  WATCH_PID=$$ setsid "$here/vision.sh" run $names > "$runs/vision_$TAG.log" 2>&1 < /dev/null &
fi
exec ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false fake_robots:=none \
  robots:="$names" "${cleaners[@]}" map_file:=v7 scenario:="$scenario" monitor:=false \
  "$DOCK_ARG":="$names" params_file:="$params" record:="$runs/fleet_$TAG.jsonl" \
  result_dir:="$runs/result_$TAG" "${arms[@]}"
