#!/usr/bin/env bash
# LLM 판단 시험을 조용한 PC에서 돈다(5 s 시한을 재므로): judge.sh <.env 폴더> [llm_judge.py 인자 ...]   기본 --repeat 5 --workers 4
# 키는 .env에서 환경 변수로만 올린다. 값은 찍지 않는다. 무거운 잠금 둘을 쥐고, 다른 Gazebo가 있으면 돌지 않는다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); TOP=$(readlink -f "$HERE/../../..")
ENV=$1/.env; shift; [ -f "$ENV" ] || { echo "no $ENV"; exit 2; }
PY=${AGENT_VENV:-$HOME/.venvs/agent-recovery}/bin/python; "$PY" "$HERE/key_check.py" "$(dirname "$ENV")" || exit
exec 7>>"$HOME/ros2camp/.heavy_run.lock" 6>>"$HOME/ros2camp/.heavy_run.lock2"
echo "waiting for the heavy locks $(date +%T)"; flock 7; flock 6; echo "locks taken $(date +%T)"
if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "a Gazebo run is going on"; exit 3; fi
set +x; set -a; . "$ENV"; set +a
[ -n "${ANTHROPIC_API_KEY:-}" ] || { echo "no ANTHROPIC_API_KEY in $ENV"; exit 2; }
cd "$TOP" || exit 1; source /opt/ros/jazzy/setup.bash
export PYTHONPATH=$TOP/pc/fleet_core:$TOP/pc/fleet_core/test:$TOP/sim/fake_robots:$TOP/pode/pode_fsm:$PYTHONPATH
uptime
[ $# -gt 0 ] || set -- --repeat 5 --workers 4
"$PY" tools/agent_recovery/llm_judge.py "$@" 7>&- 6>&-; rc=$?
uptime; echo "judge rc $rc $(date +%T)"; exit $rc
