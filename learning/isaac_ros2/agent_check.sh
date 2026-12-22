#!/bin/bash
# WSL 쪽 막힘 풀기 확인: 에이전트가 든 관제 빌드로 fleet_check.sh를 돌리고 agent_check.py로 판정한다.
# 사용: bash agent_check.sh <Windows IP> <도메인> <결과 폴더(WSL 경로)> [기다릴 s]
# AGENT: fake(기본, 가짜 모델. 도구 확인일 뿐 결과로 세지 않는다), off(룰 복구만), llm(진짜 모델),
#   hand(손으로 짠 행동을 차례로 고르는 시험 빌드. FAULT의 목록을 쓴다. 에이전트 성능이 아니다)
#   llm이면 AGENT_ENV_DIR에 키가 든 .env의 폴더(WSL 경로)를 준다. 키는 사용자가 넣는다
# AGENT_WS: feat/agent-recovery를 따로 빌드한 폴더(README.md의 만드는 법)
OUT=$3 AGENT=${AGENT:-fake}
WS=${AGENT_WS:-$HOME/gg_build/isaac_agent$([ "$AGENT" = hand ] && echo _hand)/src}
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"
fail() { echo "$1"; touch "$OUT/stop"; exit 1; }
[[ $AGENT =~ ^(fake|off|llm|hand)$ ]] || fail "AGENT must be fake, off, llm or hand"
if [ "$AGENT" = hand ]; then
  grep -q "+hand.patch" "$WS/install/.built_head" || fail "hand needs the build with hand.patch"
  python3 "$HERE/fault.py" "${FAULT:-P1}" pode1 > "$OUT/hand.json" || fail "no hand.json"
  export AGENT_HAND_FILE=$OUT/hand.json
  AGENT=fake
fi
if [ "$AGENT" != off ]; then  # 파이썬 꾸러미(와 llm이면 키)를 실물 키트와 같은 함수로 확인한다
  export AGENT_RECOVERY=1 AGENT_FAKE=$([ "$AGENT" = fake ] && echo 1 || echo 0)
  source "$WS/tools/real_pode/transport_cleaner/agent_env.sh" && agent_ready "$AGENT_ENV_DIR" || fail "the agent is not ready"
fi
cp "$WS/install/.built_head" "$OUT/fleet_build.txt"
# 실물 운반 로봇의 계획기(Smac 2D)와 진행 검사(3 s). 실물 키트의 값에서 뽑는다
SRC=$WS python3 "$WS/results/2026-12-22/agent_gz/nav_after.py" 3.0 "" smac2d "$OUT/nav_after.yaml" > /dev/null || fail "no nav_after.yaml"
export FLEET_WS=$WS/install JUDGE=agent_check.py LAUNCH_ARGS="agent:=$AGENT nav_after:=$OUT/nav_after.yaml ${AGENT_ENV_DIR:+agent_env_dir:=$AGENT_ENV_DIR}"
exec bash "$HERE/fleet_check.sh" "$@"
