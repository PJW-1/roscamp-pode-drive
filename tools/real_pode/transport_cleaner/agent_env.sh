# source 전용. AGENT_RECOVERY=1이면 관제를 띄우기 전에 에이전트가 정말 돌 수 있는지 본다(fleet.sh · Gazebo 판 run.sh가 함께 쓴다)
#   agent_ready <.env가 있는 폴더>   # 0 = 끔이거나 준비됨, 1 = 거절(까닭을 stderr에)
# 파이썬 꾸러미(anthropic · dotenv · mcp · strands)가 시스템 python에 없으면 AGENT_VENV(기본 ~/.venvs/agent-recovery)를 PYTHONPATH 끝에 더한다.
# 확인 없이 뜨면 에이전트는 한 번도 움직이지 못하고 모두 룰로 넘어가는데, 판은 멀쩡해 보인다(12-22 고르는 판 t1).
# 키가 없으면 가짜 모델이 정해진 순서로 로봇을 움직인다. 그것은 AGENT_FAKE=1로 밝힌 때만 된다. 키 값은 찍지 않는다.
agent_ready() {
  [ "${AGENT_RECOVERY:-}" = 1 ] || return 0
  local need='import anthropic, dotenv, mcp, strands' venv=${AGENT_VENV:-$HOME/.venvs/agent-recovery} site err
  if ! python3 -c "$need" 2>/dev/null; then
    site=$venv/lib/$(python3 -c 'import sys; print("python%d.%d" % sys.version_info[:2])')/site-packages
    [ -d "$site" ] || { echo "AGENT_RECOVERY=1 거절: 에이전트 꾸러미가 없다($site도 없음). 만드는 법: README.md" >&2; return 1; }
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$site"
    err=$(python3 -c "$need" 2>&1) || { echo "AGENT_RECOVERY=1 거절: 에이전트 꾸러미를 못 읽음: ${err##*$'\n'}" >&2; return 1; }
  fi
  [ "${AGENT_FAKE:-}" = 1 ] && return 0
  # SDK는 br로 압축된 응답을 brotli 1.2부터 푼다. Ubuntu 24.04의 apt판 1.1.0이 잡히면 키가 맞아도 모든 답이 APIConnectionError가 된다(12-23)
  err=$(python3 - 2>&1 <<'PY'
try:
    import brotli
except ImportError:  # 없으면 SDK가 br을 청하지 않는다
    raise SystemExit(0)
if tuple(int(n) for n in brotli.__version__.split(".")[:2]) < (1, 2):
    raise SystemExit(f"brotli {brotli.__version__}({brotli.__file__})")
PY
  ) || { echo "AGENT_RECOVERY=1 거절: ${err##*$'\n'}는 옛것이라 LLM의 답을 못 읽는다. 1.2 이상을 에이전트 가상환경에 넣는다: README.md" >&2; return 1; }
  # 관제(advisor.py load_env)와 같은 차례로 읽는다: export된 환경 변수가 앞서고, 빈 값이라도 .env가 덮지 않는다
  python3 - "$1/.env" <<'PY' ||
import os
import sys
from dotenv import load_dotenv
load_dotenv(sys.argv[1], override=False)
sys.exit(not os.environ.get("ANTHROPIC_API_KEY", "").strip())
PY
    { echo "AGENT_RECOVERY=1 거절: $1/.env와 환경 변수에 ANTHROPIC_API_KEY가 없다(빈 환경 변수는 .env보다 앞서므로 unset한다. 가짜 응답으로 돌리려면 AGENT_FAKE=1)" >&2; return 1; }
}
