#!/usr/bin/env bash
# 재현 판 한 묶음: 판(Nav2 + 운동학 + pode_fsm)을 띄우고 trial.py를 돌린 뒤 내 프로세스 그룹만 내린다.
# 사용:
#   tools/fpcr_bench/run.sh OUT_DIR VARIANT CASES N [FSM_PARAMS_YAML]
#     VARIANT  V0(취소 뒤 B) · V1 · V2(취소 없이 B)
#     CASES    쉼표로: g0,g1,g5,g20,near,order,single
#     N        경우마다 판 수(order · single은 FPCR_N_ORDER · FPCR_N_SINGLE이 있으면 그 값)
# 환경 변수: FPCR_DOMAIN(기본 64), FPCR_INSTALL(기본 ~/gg_build/fpcr-bench/install)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
OUT=$1; VARIANT=$2; CASES=$3; N=$4; FSMP=${5:-}
INSTALL=${FPCR_INSTALL:-$HOME/gg_build/fpcr-bench/install}
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/pinky_pro/install/local_setup.bash" ] && source "$HOME/pinky_pro/install/local_setup.bash"
source "$INSTALL/local_setup.bash"
set -u
export ROS_DOMAIN_ID=${FPCR_DOMAIN:-64} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] [{time}] [{name}]: {message}'
export RCUTILS_COLORIZED_OUTPUT=0 PYTHONUNBUFFERED=1
python3 "$HERE/make_params.py" "$OUT/cfg" pode3 > /dev/null || exit 2
ARGS=(params:="$OUT/cfg/nav2_bench.yaml" map:="$OUT/cfg/open.yaml")
[ -n "$FSMP" ] && ARGS+=(fsm_params:="$(readlink -f "$FSMP")")
echo "$(date -Is) $VARIANT $CASES N=$N domain $ROS_DOMAIN_ID fsm_params=${FSMP:-none}" >> "$OUT/runs.txt"
# 판은 새 세션(프로세스 그룹)으로 띄워 그 그룹만 내린다
setsid nice -n 19 ros2 launch "$HERE/bench.launch.py" "${ARGS[@]}" > "$OUT/stack.log" 2>&1 &
PGID=$!
stop() {
  kill -INT -- "-$PGID" 2>/dev/null
  for _ in $(seq 20); do kill -0 -- "-$PGID" 2>/dev/null || return; sleep 0.5; done
  kill -KILL -- "-$PGID" 2>/dev/null
}
trap stop EXIT
trap 'exit 130' INT TERM
nice -n 19 python3 "$HERE/trial.py" --out "$OUT/trials.jsonl" --log "$OUT/stack.log" \
  --variant "$VARIANT" --cases "$CASES" --n "$N" \
  ${FPCR_N_ORDER:+--n-order $FPCR_N_ORDER} ${FPCR_N_SINGLE:+--n-single $FPCR_N_SINGLE} \
  2>&1 | tee -a "$OUT/trial.out"
rc=${PIPESTATUS[0]}
echo "$(date -Is) trial.py exit $rc" >> "$OUT/runs.txt"
exit "$rc"
