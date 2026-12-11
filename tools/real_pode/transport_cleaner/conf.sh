# source 전용. 운반 2 + 청소 1 판의 설정 파일을 읽는다(없으면 환경 값만 쓴다)
#   CONF=<파일> 또는 ~/.config/iponic/transport_cleaner.conf. 틀은 run.conf.example
#   PROFILE=<파일>이면 설정 파일 다음에 이 파일도 읽는다(시연 프로필, 예: demo_1214.conf). 프로필 값이 설정 파일 값보다 앞선다
# 이미 환경에 준 값이 두 파일 값보다 앞선다
_tc_conf=${CONF:-$HOME/.config/iponic/transport_cleaner.conf}
_tc_prof=${PROFILE:-}
if [ -n "${CONF:-}" ] && [ ! -e "$_tc_conf" ]; then
  echo "conf.sh: 설정 파일이 없다: $_tc_conf"; return 2
fi
if [ -n "$_tc_prof" ] && [ ! -f "$_tc_prof" ]; then
  echo "conf.sh: 프로필 파일이 없다: $_tc_prof"; return 2
fi
_tc_keep=$(for _v in HOSTS CLEANER ROBOTS OUT NAV2FLEET_WS_SETUP CLEAN_MAX_LAPS LOC_TRUST \
    DOCK_FRONT DOCK_MODE ALLOW_DOCK_NODE CLEAN_EDGE_EVERY CLEAN_CORNER_R FAKE_ARMS NAV_CTL NAV_PLANNER LOCAL_INFLATION CLEANER_NAV; do
  [ -n "${!_v+x}" ] && printf '%s=%q\n' "$_v" "${!_v}"; done)
if [ -f "$_tc_conf" ]; then
  # shellcheck disable=SC1090
  source "$_tc_conf" || { echo "conf.sh: 설정 파일을 못 읽음: $_tc_conf"; return 2; }
fi
if [ -n "$_tc_prof" ]; then
  # shellcheck disable=SC1090
  source "$_tc_prof" || { echo "conf.sh: 프로필 파일을 못 읽음: $_tc_prof"; return 2; }
fi
eval "$_tc_keep"
unset _tc_keep _v _tc_conf _tc_prof
