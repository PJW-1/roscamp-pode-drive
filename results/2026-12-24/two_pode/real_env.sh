# source 전용. 두 대 장면 실물 판의 값(REAL.md). 창마다 같은 줄로 읽는다: 로봇과 관제가 늘 같은 스위치를 받게 하려는 것이다
#   source real_env.sh rule <판 이름>     지금 규칙
#   source real_env.sh llm <판 이름>      LLM
#   source real_env.sh stop               정지 창(판 이름이 필요 없다)
_t=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
case ${1:-} in rule|llm) [[ ${2:-} =~ ^[A-Za-z0-9_-]+$ ]] || { echo "real_env.sh: 판 이름이 필요하다(글자 A-Za-z0-9 _ -)"; unset _t; return 2; } ;;
  stop) ;; *) echo "usage: source real_env.sh rule|llm <판 이름>  또는  source real_env.sh stop"; unset _t; return 2 ;; esac
export CONF=$_t/real_hosts.conf PROFILE=$_t/real.conf IPONIC_REPO=$(cd "$_t/../../.." && pwd)
export K=$IPONIC_REPO/tools/real_pode/transport_cleaner OUT=${TWO_OUT:-$HOME/iponic_runs/two_pode}
export NAV2FLEET_WS_SETUP=$HOME/ros2camp/build_two_pode/install/setup.bash
[ ! -f "$HOME/real_1214/step6/shm16.xml" ] || export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/real_1214/step6/shm16.xml
# 이 창에 남은 값은 두 설정 파일보다 앞선다. 앞 판의 값이 안전 설정이나 시작 자리 확인을 끄지 않게, 키트가 받는 이름과 두 파일에 적힌 이름을 모두 지운다
unset PARALLEL IDLE_TIMEOUT $({ sed -n '/for _v in /,/; do$/p' "$K/conf.sh"; grep -hv '^[[:space:]]*#' "$CONF" "$PROFILE" "$K/real_1217.conf" | grep -oE '(^|[^A-Za-z0-9_])[A-Z_][A-Z0-9_]*='; } |
  grep -oE '[A-Z][A-Z0-9_]+' | grep -vxE 'OUT|NAV2FLEET_WS_SETUP|AGENT_ENV_DIR|AGENT_VENV' | sort -u)
[ "$1" != stop ] || { echo "정지 창: $K/robots.sh stop"; unset _t; return 0; }
export TAG=$2
if [ "$1" = llm ]; then
  export AGENT_RECOVERY=1 AGENT_TOUCH=1 AGENT_PAIR=1 AGENT_FACTS=1 AGENT_TIMEOUT_S=25.0 AGENT_MORE_S=15.0 AGENT_ENV_DIR=${AGENT_ENV_DIR:-$HOME/.config/pode_agent}
  export AGENT_MEMORY=$OUT/memory_$TAG.jsonl AGENT_LOG=$OUT/agent_$TAG.jsonl AGENT_RUN_ID=$TAG   # 기억은 판마다 새로(시뮬과 같다)
else
  export AGENT_RECOVERY=0 AGENT_TOUCH=0 AGENT_PAIR=0 AGENT_FACTS=0; unset AGENT_TIMEOUT_S AGENT_MORE_S AGENT_MEMORY AGENT_LOG AGENT_RUN_ID
fi
unset _t
echo "$TAG: $1, 기록 $OUT"
