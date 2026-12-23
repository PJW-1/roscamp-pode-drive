#!/usr/bin/env bash
# AI 복구 비교 6판을 지금 코드로(README.md): AGENT_ENV_DIR=<.env 폴더> run6.sh [판 이름 ...]   기본 GA1 GB1 GA2 GB2 GA3 GB3
# 판은 지난 비교의 도구(agent_arm/turns.sh → arm.sh → agent_gz/run.sh)를 그대로 부른다. 여기서 더하는 것은 빌드 자리와 비용 상한뿐이다
# 비용: 판 앞에서 budget.py가 남은 돈으로 그 판의 요청 상한을 정하고, 모자라면 멈춘다(exit 8). 도는 동안에도 3 s마다 다시 셈해
#   무효로 다시 도는 판(b · c)의 상한을 고치고, 다 썼으면 도는 판도 멈춘다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
export GZ_OUT=${GZ_OUT:-$HOME/gz_runs/agentcmp3} SRC=${SRC:-$HOME/gg_build/agentgz_now/src}
PARAMS=$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml; LIMIT=1.0; mkdir -p "$GZ_OUT"
[ $# -gt 0 ] || set -- GA1 GB1 GA2 GB2 GA3 GB3
for run; do [[ $run =~ ^G[AB][1-3]$ ]] || { echo "not an agent run: $run"; exit 2; }; done
grep -q '^agent_rl_policy: ""' "$PARAMS" || { echo "rl_escape is not off"; exit 2; }
turns=; watch=
# arm.sh를 세워 다음 판을 시작하지 못하게 하고, run.sh가 TERM을 받아 스스로 다 치운 뒤(run.sh의 trap) arm.sh를 끝낸다
#   arm.sh를 먼저 끝내면 turns.sh도 끝나, 치우는 도중에 guard.sh가 같은 프로그램을 멈춘다
stop_run() {
  local a r k
  for a in $(pgrep -P "$1" -f "agent_arm/arm.sh"); do
    kill -STOP "$a"; r=$(pgrep -P "$a" -f "agent_gz/run.sh")
    if [ -n "$r" ]; then kill -TERM "$r"; for k in $(seq 1200); do case $(ps -o stat= -p "$r") in "" | Z*) break ;; esac; sleep 0.5; done; fi
    kill -TERM "$a"; kill -CONT "$a"
  done
}
tell() { while sleep 3; do nice -n 19 python3 "$HERE/budget.py" "$GZ_OUT" "$PARAMS" "$LIMIT"; [ $? != 9 ] || { echo "the money is gone: stopping the run"; stop_run "$1"; return; }; done >> "$GZ_OUT/budget.log" 2>&1; }
trap 'echo "signal: stopping"; [ -z "$watch" ] || kill $watch; [ -z "$turns" ] || { stop_run $turns; wait $turns; }; exit 130' INT TERM HUP
for run; do
  python3 "$HERE/budget.py" "$GZ_OUT" "$PARAMS" "$LIMIT" || { echo "money limit: stopped before $run"; exit 8; }
  bash "$HERE/../agent_arm/turns.sh" "$run" & turns=$!
  tell $turns & watch=$!
  wait $turns; rc=$?; turns=
  kill $watch 2>/dev/null; wait $watch 2>/dev/null; watch=
  [ $rc = 0 ] || { python3 "$HERE/budget.py" "$GZ_OUT" "$PARAMS" "$LIMIT"; echo "stopped at $run ($rc)"; exit $rc; }
done
python3 "$HERE/budget.py" "$GZ_OUT" "$PARAMS" "$LIMIT"; echo "six runs done $(date +%T)"
