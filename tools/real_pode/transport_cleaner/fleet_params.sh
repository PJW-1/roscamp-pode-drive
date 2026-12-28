# source 전용. fleet.sh가 판마다 쓰는 관제 파라미터 사본과 launch 인자를 정한다(시험: test_fleet.sh)
#   make_params SRC OUT   # SRC(팀 기본 fleet_params.yaml)에서 아래 키의 줄만 바꿔 OUT에 쓴다
# 환경(conf.sh가 읽는다, 비면 지금 동작):
#   CLEAN_MAX_LAPS  청소 바퀴 수(기본 1)
#   DOCK_FRONT      비거나 false: SRC에 dock_front 키가 있으면 false로 쓴다(없으면 그대로). true: DOCK_MODE=node일 때만
#   DOCK_MODE       wait(기본): dock_wait_robots(PC 대역) | node: dock_node_robots(팀 pode_dock), DOCK_FRONT=true와 ALLOW_DOCK_NODE=1이 필요
#   CLEAN_EDGE_EVERY 비면 그대로. 주면 0 이상의 정수를 clean_edge_every에 쓴다(이 바퀴 수마다 가장자리 한 바퀴)
#   CLEAN_CORNER_R  비면 그대로. 주면 SRC에 clean_edge_corner_radius_m 키가 있어야 하고 0 또는 0.10~0.15.
#                   0이 아니면 가장자리 바퀴가 있어야 한다(CLEAN_EDGE_EVERY, 비면 SRC의 clean_edge_every가 1 이상)
#   DOCK_EXIT_REPLAN 비면 그대로. true 또는 false면 SRC의 dock_exit_replan 키에 쓴다(키가 없으면 거절). Gazebo 합격 뒤에만 true
#   KEEPOUT_BACKOUT 비면 그대로. true 또는 false면 SRC의 keepout_backout 키에 쓴다(키가 없으면 거절, 금지 구역 안에서 막히면 되돌아 나오기)
#   CLEAN_AVOID     비면 그대로. true 또는 false면 SRC의 clean_avoid 키에 쓴다(키가 없으면 거절, 청소 줄 위 물건 돌아가기)
#   CLEAN_DOCK      비면 그대로. true 또는 false면 SRC의 clean_home_dock 키에 쓴다(키가 없으면 거절). true는 DOCK_MODE=node일 때만(청소 집 칸 마커 도킹)
#   CLEAN_ROUTE_LEGS · CLEAN_SKIP_PARKED  비면 그대로. true 또는 false면 SRC의 clean_route_legs · clean_skip_parked 키에 쓴다(키가 없으면 거절)
#   CLEAN_NAV2_AVOID 비면 그대로. true 또는 false면 SRC의 clean_nav2_avoid 키에 쓴다(키가 없으면 거절). true는 clean_avoid도 켜져 있어야 한다(아니면 load_params가 거절)
#   CLEAN_TRIM_PARKED 비면 그대로. true 또는 false면 SRC의 clean_trim_parked 키에 쓴다(키가 없으면 거절). true는 clean_skip_parked도 켜져 있어야 한다(아니면 load_params가 거절)
#   CLEAN_AVOID_REMEMBER 비면 그대로. true 또는 false면 SRC의 clean_avoid_remember 키에 쓴다(키가 없으면 거절). true는 clean_avoid도 켜져 있어야 한다(아니면 load_params가 거절)
#   CLEAN_AVOID_NEAR_SHELF · CLEAN_AVOID_EDGE · CLEAN_AVOID_HOLD · CLEAN_AVOID_SWEEP  비면 그대로. true 또는 false면 SRC의 같은 이름 키(소문자)에 쓴다
#                   (키가 없으면 거절). true는 clean_avoid도 켜져 있어야 한다(아니면 load_params가 거절)
#   CLEAN_HOLD_ETA  비면 그대로. true 또는 false면 SRC의 clean_hold_eta 키에 쓴다(키가 없으면 거절, 막힌 줄이 늦게 풀리면 다른 줄부터)
#   MERGE_SLOWDOWN  비면 그대로. true 또는 false면 SRC의 merge_slowdown 키에 쓴다(키가 없으면 거절, 곧 빌 도크 앞에서 운반 로봇을 늦추기).
#                   로봇이 FLEET_PACE=1이어야 듣는다. 아니면 경고만 한다(상한이 닿지 않는다)
#   OUTBOUND_EXPRESS 비면 그대로. true 또는 false면 SRC의 outbound_express 키에 쓴다(키가 없으면 거절, 작업대에서 출고대로는 직원통로로만)
#   RETURN_AISLE    비면 그대로. true 또는 false면 SRC의 return_aisle 키에 쓴다(키가 없으면 거절, 작업대로 돌아가는 통로를 관제가 고르기)
#   WAIT_FROM_ETA   비면 그대로. true 또는 false면 SRC의 wait_from_eta 키에 쓴다(키가 없으면 거절, 길 값의 기다림을 고정값 대신 그 자리가 빌 예상 시각으로 재기)
#   CLEAN_NO_PREWAIT 비면 그대로. true 또는 false면 SRC의 clean_no_prewait 키에 쓴다(키가 없으면 거절, 청소 줄을 운반 로봇의 예약 · 앞길 때문에 미리 막지 않기)
#   CLEAN_YIELD_FAST 비면 그대로. true 또는 false면 SRC의 clean_yield_fast 키에 쓴다(키가 없으면 거절, 비킬 자리 찾기를 빠르게 · 시간 상한)
#   CLEAN_CLOSE_ON_POSE 비면 그대로. true 또는 false면 SRC의 clean_close_on_pose 키에 쓴다(키가 없으면 거절, 다가옴은 새 자세로만 판단)
#   CLEAN_CLOSE_MARGIN_M 비면 그대로. 0 이상의 실수를 clean_close_margin_m에 쓴다(0=여유 없음, 키가 없으면 거절, 세운 뒤 다시 보내는 문턱 여유)
#   CLEAN_CLOSE_SKIP_DOCK 비면 그대로. true 또는 false면 SRC의 clean_close_skip_dock 키에 쓴다(키가 없으면 거절, 도킹 중인 로봇은 다가옴으로 보지 않기)
#   START_SETTLE_S 비면 그대로. 0 이상의 실수를 start_settle_s에 쓴다(0=바로 출발, 키가 없으면 거절, 켠 뒤 자세가 이만큼 이어져야 첫 goal)
#   CLEAN_HOME_MEET 비면 그대로. true 또는 false면 SRC의 clean_home_meet 키에 쓴다(키가 없으면 거절, 집 가는 다리에서도 만나면 서기)
#   CLEAN_CONFLICT_SKIP_START 비면 그대로. true 또는 false면 SRC의 clean_conflict_skip_start 키에 쓴다(키가 없으면 거절, 곁에 선 로봇 검사에서 다리 첫 점 빼기)
#   CLEAN_REJOIN_CHECK 비면 그대로. true 또는 false면 SRC의 clean_rejoin_check 키에 쓴다(키가 없으면 거절, 회피 다리를 보내기 전에 복귀점 앞 줄 보기)
#   CLEAN_YIELD_BAND_AHEAD · CLEAN_YIELD_MARGIN_ZERO 비면 그대로. true 또는 false면 SRC의 같은 이름 키(소문자)에 쓴다(키가 없으면 거절,
#                   비킬 자리 후보를 앞 띠로만 거르기 · 거를 때 여유 0)
#   CLEAN_PRIVATE_LEAVE  비면 그대로. true 또는 false를 clean_private_leave에 쓴다
#   CLEAN_PRIVATE_GOAL_M 비면 그대로. 0(끔) 또는 clean_reach_m 이상의 실수를 clean_private_goal_m에 쓴다
#   CLEAN_SHARE     비면 그대로. true 또는 false를 clean_share에 쓴다
#   CLEAN_EDGE_GAP_M    비면 그대로. 0 또는 0.03~0.06을 clean_edge_gap_m에 쓴다
#   CLEAN_EDGE_END_IN_M 비면 그대로. 0 또는 0.025~0.10을 clean_edge_end_in_m에 쓴다
#                   둘 다 0이 아니면 CLEAN_CORNER_R처럼 가장자리 바퀴가 있어야 한다
#   CLEAN_WAIT_NEAR_M 비면 그대로. 주면 0 이상의 실수를 clean_wait_near_m에 쓴다(0=끔, 키가 없으면 거절)
#   ETA_PROFILE     비면 그대로. rpp 또는 mppi를 eta_profile에 쓴다(키가 없으면 거절). 값이 비어 있는 프로필(mppi)은 load_params가 거절한다
#   AGENT_RECOVERY  비면 그대로. 0 또는 1을 agent_recovery(false · true)에 쓴다(키가 없으면 거절, LLM 에이전트 복구, 기본 끔)
#   AGENT_TOUCH     비면 그대로. 0 또는 1을 agent_touch에 쓴다(키가 없으면 거절). 1은 AGENT_RECOVERY=1과 함께만. robots.sh가 같은 변수로 로봇도 켠다
#   AGENT_PAIR      비면 그대로. 0 또는 1을 agent_pair에 쓴다(키가 없으면 거절, 답 한 번에 두 로봇을 함께 움직이기). 1은 AGENT_RECOVERY=1과 함께만. 관제에만 있다
#   AGENT_TIMEOUT_S 비면 그대로. 0보다 큰 실수(초)를 agent_timeout_s에 쓴다(판단 하나의 첫 답 시한)
#   AGENT_MORE_S    비면 그대로. 0 이상의 실수(초)를 agent_more_s에 쓴다(거절되어 다시 고를 때마다 더 주는 시간. 키가 없으면 거절). 둘 다 AGENT_RECOVERY=1과 함께만
#   AGENT_FAKE      비면 그대로. 0 또는 1을 agent_fake에 쓴다(1이면 키가 있어도 가짜 응답. 가짜 판은 결과로 세지 않는다)
#   AGENT_MEMORY    비면 그대로. 에이전트 기억 JSONL 경로를 agent_memory_path에 쓴다(글자 A-Za-z0-9 _ . / ~ -만)
#   AGENT_LOG       비면 그대로. 에이전트 판단 기록 JSONL 경로를 agent_log_path에 쓴다(모델에 보낸 상태 · 고른 도구와 까닭. 같은 글자만)
#   AGENT_RUN_ID    비면 그대로. 기억에 적는 판 이름을 agent_run_id에 쓴다(글자 A-Za-z0-9 _ . -만)
#   AGENT_ENV_DIR   AGENT_RECOVERY=1일 때만 본다. 비면 그대로. .env(LLM 키)를 찾을 폴더를 agent_env_dir에 쓴다(글자 A-Za-z0-9 _ . / ~ -만). fleet.sh는 비면 저장소 맨 위를 준다
#   FAKE_ARMS       비면 pc.launch.py 기본(가짜 팔 셋). none 또는 arm_left · arm_right · arm_ship 가운데 몇(왼쪽 · 오른쪽은 함께)
# 성공하면 0과 함께 PARAM_KEYS("키=값 ..." 바꾼 키), DOCK_ARG(launch 인자 이름), ARMS_ARG(fake_arms 인자 또는 빈 값),
# PARAM_NOTE(시작 줄에 찍을 요약)를 둔다. 거절하면 이유를 stderr에 쓰고 0이 아닌 값
make_params() {
  local src=$1 out=$2 laps=${CLEAN_MAX_LAPS:-1} df=${DOCK_FRONT:-} mode=${DOCK_MODE:-wait} r=${CLEAN_CORNER_R:-}
  local arms=${FAKE_ARMS:-} a seen=" " sedargs=() edge=${CLEAN_EDGE_EVERY:-} der=${DOCK_EXIT_REPLAN:-} ca=${CLEAN_AVOID:-} chd=${CLEAN_DOCK:-}
  local wn=${CLEAN_WAIT_NEAR_M:-} pg=${CLEAN_PRIVATE_GOAL_M:-} cm=${CLEAN_CLOSE_MARGIN_M:-} ep=${ETA_PROFILE:-} sw sn sk sv lo hi
  PARAM_KEYS= DOCK_ARG= ARMS_ARG= PARAM_NOTE=
  [[ $laps =~ ^(0|[1-9][0-9]*)$ ]] || { echo "bad CLEAN_MAX_LAPS: $laps (0 이상의 정수, 앞자리 0 없음)" >&2; return 2; }
  case $df in ''|false|true) ;; *) echo "bad DOCK_FRONT: use false or true (or unset)" >&2; return 2 ;; esac
  case $mode in
    wait) DOCK_ARG=dock_wait_robots
      if [ "$df" = true ]; then
        # 지금 있는 도킹 서버는 PC 대역(dock_wait)뿐이고, 대역은 주차 Dock("P-x")을 ABORT한다(P-x는 도킹 자리가 아님) → 로봇이 격리된다
        echo "DOCK_FRONT=true는 거절: 지금 도킹 서버는 PC 대역(dock_wait_robots)뿐이고 대역은 주차 Dock(P-x)을 중단시킨다." \
          "팀 pode_dock이 들어온 뒤에만 DOCK_MODE=node와 함께 켠다" >&2; return 2
      fi ;;
    node) DOCK_ARG=dock_node_robots
      [ "$df" = true ] || { echo "DOCK_MODE=node는 DOCK_FRONT=true와 함께만 쓴다" >&2; return 2; }
      if [ "${ALLOW_DOCK_NODE:-}" != 1 ]; then
        echo "DOCK_MODE=node는 거절: 도킹 노드(pode_dock dock.launch.py)가 들어간 묶음에서만 쓴다. 이 안전장치는 그 확인을 사람이 하게 하려는 것이다." \
          "확인했으면 ALLOW_DOCK_NODE=1로 켠다" >&2; return 2
      fi
      echo "경고: DOCK_MODE=node(ALLOW_DOCK_NODE=1). 이 트리에 pode_dock dock.launch.py가 없으면 launch가 멈춘다" >&2 ;;
    *) echo "bad DOCK_MODE: use wait or node" >&2; return 2 ;;
  esac
  # 청소 바퀴 수는 늘 쓴다(지금 동작)
  sedargs=(-e "s/^clean_max_laps: [0-9]+( |\$)/clean_max_laps: $laps\\1/")
  PARAM_KEYS="clean_max_laps=$laps"
  # dock_front: 팀 기본(시뮬)은 true지만 PC 대역은 주차 Dock을 중단시키므로 실물 판에서는 false(주차는 보통 nav goal)
  if grep -q '^dock_front:' "$src"; then
    [ -n "$df" ] || df=false
    sedargs+=(-e "s/^dock_front: *[a-z]+( |\$)/dock_front: $df\\1/")
    PARAM_KEYS+=" dock_front=$df"
  elif [ "$df" = true ]; then
    echo "DOCK_FRONT=true인데 $src에 dock_front 키가 없다" >&2; return 2
  fi
  if [ -n "$edge" ]; then
    [[ $edge =~ ^(0|[1-9][0-9]*)$ ]] || { echo "bad CLEAN_EDGE_EVERY: $edge (0 이상의 정수, 앞자리 0 없음)" >&2; return 2; }
    grep -Eq '^clean_edge_every: *[0-9]+( |$)' "$src" || { echo "CLEAN_EDGE_EVERY 거절: $src에 clean_edge_every 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^clean_edge_every: *[0-9]+( |\$)/clean_edge_every: $edge\\1/")
    PARAM_KEYS+=" clean_edge_every=$edge"
  else
    edge=$(sed -nE 's/^clean_edge_every: *([0-9]+)( .*)?$/\1/p' "$src" | head -1)
  fi
  if [ -n "$der" ]; then
    case $der in true|false) ;; *) echo "bad DOCK_EXIT_REPLAN: $der (true 또는 false)" >&2; return 2 ;; esac
    grep -Eq '^dock_exit_replan: *[a-z]+( |$)' "$src" || { echo "DOCK_EXIT_REPLAN 거절: $src에 dock_exit_replan 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^dock_exit_replan: *[a-z]+( |\$)/dock_exit_replan: $der\\1/")
    PARAM_KEYS+=" dock_exit_replan=$der"
  fi
  if [ -n "$ca" ]; then
    case $ca in true|false) ;; *) echo "bad CLEAN_AVOID: $ca (true 또는 false)" >&2; return 2 ;; esac
    grep -Eq '^clean_avoid: *[a-z]+( |$)' "$src" || { echo "CLEAN_AVOID 거절: $src에 clean_avoid 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^clean_avoid: *[a-z]+( |\$)/clean_avoid: $ca\\1/")
    PARAM_KEYS+=" clean_avoid=$ca"
  fi
  if [ -n "$chd" ]; then
    case $chd in true|false) ;; *) echo "bad CLEAN_DOCK: $chd (true 또는 false)" >&2; return 2 ;; esac
    grep -Eq '^clean_home_dock: *[a-z]+( |$)' "$src" || { echo "CLEAN_DOCK 거절: $src에 clean_home_dock 키가 없다" >&2; return 2; }
    if [ "$chd" = true ] && [ "$mode" != node ]; then
      echo "CLEAN_DOCK=true 거절: 청소 로봇 집 칸 도킹은 도킹 노드(DOCK_MODE=node)가 받는다" >&2; return 2
    fi
    sedargs+=(-e "s/^clean_home_dock: *[a-z]+( |\$)/clean_home_dock: $chd\\1/")
    PARAM_KEYS+=" clean_home_dock=$chd"
  fi
  for sw in KEEPOUT_BACKOUT:keepout_backout CLEAN_ROUTE_LEGS:clean_route_legs CLEAN_SKIP_PARKED:clean_skip_parked CLEAN_NAV2_AVOID:clean_nav2_avoid CLEAN_TRIM_PARKED:clean_trim_parked CLEAN_AVOID_REMEMBER:clean_avoid_remember \
    CLEAN_AVOID_NEAR_SHELF:clean_avoid_near_shelf CLEAN_AVOID_EDGE:clean_avoid_edge CLEAN_AVOID_HOLD:clean_avoid_hold CLEAN_AVOID_SWEEP:clean_avoid_sweep CLEAN_HOLD_ETA:clean_hold_eta MERGE_SLOWDOWN:merge_slowdown OUTBOUND_EXPRESS:outbound_express RETURN_AISLE:return_aisle WAIT_FROM_ETA:wait_from_eta CLEAN_NO_PREWAIT:clean_no_prewait CLEAN_YIELD_FAST:clean_yield_fast CLEAN_CLOSE_ON_POSE:clean_close_on_pose \
    CLEAN_CLOSE_SKIP_DOCK:clean_close_skip_dock CLEAN_HOME_MEET:clean_home_meet CLEAN_CONFLICT_SKIP_START:clean_conflict_skip_start CLEAN_REJOIN_CHECK:clean_rejoin_check \
    CLEAN_YIELD_BAND_AHEAD:clean_yield_band_ahead CLEAN_YIELD_MARGIN_ZERO:clean_yield_margin_zero \
    CLEAN_PRIVATE_LEAVE:clean_private_leave \
    CLEAN_SHARE:clean_share; do
    sn=${sw%%:*}; sk=${sw#*:}; sv=${!sn:-}
    [ -n "$sv" ] || continue
    case $sv in true|false) ;; *) echo "bad $sn: $sv (true 또는 false)" >&2; return 2 ;; esac
    grep -Eq "^$sk: *[a-z]+( |\$)" "$src" || { echo "$sn 거절: $src에 $sk 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^$sk: *[a-z]+( |\$)/$sk: $sv\\1/")
    PARAM_KEYS+=" $sk=$sv"
  done
  if [ "${MERGE_SLOWDOWN:-}" = true ] && [ "${FLEET_PACE:-}" != 1 ]; then
    echo "경고: MERGE_SLOWDOWN=true인데 FLEET_PACE=1이 아니다. 관제가 보내는 속도 상한을 로봇이 듣지 않아 늦추지 않는다" >&2
  fi
  # 에이전트 복구
  if [ "${AGENT_TOUCH:-}" = 1 ] && [ "${AGENT_RECOVERY:-}" != 1 ]; then
    echo "AGENT_TOUCH=1 거절: 에이전트의 움직임에만 쓰므로 AGENT_RECOVERY=1과 함께 준다" >&2; return 2
  fi
  if [ "${AGENT_PAIR:-}" = 1 ] && [ "${AGENT_RECOVERY:-}" != 1 ]; then
    echo "AGENT_PAIR=1 거절: 에이전트가 고르는 도구의 스위치라 AGENT_RECOVERY=1과 함께 준다" >&2; return 2
  fi
  for sw in AGENT_RECOVERY:agent_recovery AGENT_TOUCH:agent_touch AGENT_PAIR:agent_pair AGENT_FAKE:agent_fake; do
    sn=${sw%%:*}; sk=${sw#*:}; sv=${!sn:-}
    [ -n "$sv" ] || continue
    case $sv in 0) sv=false ;; 1) sv=true ;; *) echo "bad $sn: $sv (0 또는 1)" >&2; return 2 ;; esac
    grep -Eq "^$sk: *[a-z]+( |\$)" "$src" || { echo "$sn 거절: $src에 $sk 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^$sk: *[a-z]+( |\$)/$sk: $sv\\1/")
    PARAM_KEYS+=" $sk=$sv"
  done
  for sw in AGENT_TIMEOUT_S:agent_timeout_s AGENT_MORE_S:agent_more_s; do
    sn=${sw%%:*}; sk=${sw#*:}; sv=${!sn:-}
    [ -n "$sv" ] || continue
    [ "${AGENT_RECOVERY:-}" = 1 ] || { echo "$sn=$sv 거절: 에이전트의 판단 시한이라 AGENT_RECOVERY=1과 함께 준다" >&2; return 2; }
    [[ $sv =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "bad $sn: $sv (초, 0 이상의 실수)" >&2; return 2; }
    grep -Eq "^$sk: *[0-9.]+( |\$)" "$src" || { echo "$sn 거절: $src에 $sk 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^$sk: *[0-9.]+( |\$)/$sk: $sv\\1/")
    PARAM_KEYS+=" $sk=$sv"
  done
  for sw in AGENT_MEMORY:agent_memory_path:'^[A-Za-z0-9_./~-]+$' AGENT_LOG:agent_log_path:'^[A-Za-z0-9_./~-]+$' AGENT_RUN_ID:agent_run_id:'^[A-Za-z0-9_.-]+$' AGENT_ENV_DIR:agent_env_dir:'^[A-Za-z0-9_./~-]+$'; do
    IFS=: read -r sn sk lo <<< "$sw"
    [ "$sn" != AGENT_ENV_DIR ] || [ "${AGENT_RECOVERY:-}" = 1 ] || continue  # 끄면 보지도 쓰지도 않는다
    sv=${!sn:-}
    [ -n "$sv" ] || continue
    [[ $sv =~ $lo ]] || { echo "bad $sn: $sv (글자 ${lo})" >&2; return 2; }
    ov='("[^"]*"|[^"# ][^# ]*)'  # 원본 값은 따옴표가 있거나 없다(agent_memory_path: ~/.ros/...)
    grep -Eq "^$sk: *$ov( |\$)" "$src" || { echo "$sn 거절: $src에 $sk 키가 없다" >&2; return 2; }
    sedargs+=(-e "s,^$sk: *$ov( |\$),$sk: \"$sv\"\\2,")  # 값에 쉼표가 없다(위 글자 검사)
    PARAM_KEYS+=" $sk=\"$sv\""
  done
  if [ -n "$wn" ]; then
    [[ $wn =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "bad CLEAN_WAIT_NEAR_M: $wn (0 이상의 실수, 0=끔)" >&2; return 2; }
    grep -Eq '^clean_wait_near_m: *[0-9.]+( |$)' "$src" || { echo "CLEAN_WAIT_NEAR_M 거절: $src에 clean_wait_near_m 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^clean_wait_near_m: *[0-9.]+( |\$)/clean_wait_near_m: $wn\\1/")
    PARAM_KEYS+=" clean_wait_near_m=$wn"
  fi
  if [ -n "$pg" ]; then
    [[ $pg =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "bad CLEAN_PRIVATE_GOAL_M: $pg (0 이상의 실수, 0=끔)" >&2; return 2; }
    grep -Eq '^clean_private_goal_m: *[0-9.]+( |$)' "$src" || { echo "CLEAN_PRIVATE_GOAL_M 거절: $src에 clean_private_goal_m 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^clean_private_goal_m: *[0-9.]+( |\$)/clean_private_goal_m: $pg\\1/")
    PARAM_KEYS+=" clean_private_goal_m=$pg"
  fi
  if [ -n "$cm" ]; then
    [[ $cm =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "bad CLEAN_CLOSE_MARGIN_M: $cm (0 이상의 실수, 0=여유 없음)" >&2; return 2; }
    grep -Eq '^clean_close_margin_m: *[0-9.]+( |$)' "$src" || { echo "CLEAN_CLOSE_MARGIN_M 거절: $src에 clean_close_margin_m 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^clean_close_margin_m: *[0-9.]+( |\$)/clean_close_margin_m: $cm\\1/")
    PARAM_KEYS+=" clean_close_margin_m=$cm"
  fi
  if [ -n "${START_SETTLE_S:-}" ]; then
    local ss=$START_SETTLE_S
    [[ $ss =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "bad START_SETTLE_S: $ss (0 이상의 실수, 0=바로 출발)" >&2; return 2; }
    grep -Eq '^start_settle_s: *[0-9.]+( |$)' "$src" || { echo "START_SETTLE_S 거절: $src에 start_settle_s 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^start_settle_s: *[0-9.]+( |\$)/start_settle_s: $ss\\1/")
    PARAM_KEYS+=" start_settle_s=$ss"
  fi
  if [ -n "$ep" ]; then
    case $ep in rpp|mppi) ;; *) echo "bad ETA_PROFILE: $ep (rpp 또는 mppi)" >&2; return 2 ;; esac
    grep -Eq '^eta_profile: *[a-z0-9_]+( |$)' "$src" || { echo "ETA_PROFILE 거절: $src에 eta_profile 키가 없다" >&2; return 2; }
    sedargs+=(-e "s/^eta_profile: *[a-z0-9_]+( |\$)/eta_profile: $ep\\1/")
    PARAM_KEYS+=" eta_profile=$ep"
  fi
  if [ -n "$r" ]; then
    grep -q '^clean_edge_corner_radius_m:' "$src" \
      || { echo "CLEAN_CORNER_R 거절: 이 트리에는 모서리 원호 코드가 없다($src에 clean_edge_corner_radius_m 없음)" >&2; return 2; }
    [[ $r =~ ^[0-9]+(\.[0-9]+)?$ ]] && awk -v x="$r" 'BEGIN { exit !(x == 0 || (x >= 0.10 && x <= 0.15)) }' \
      || { echo "bad CLEAN_CORNER_R: $r (0 또는 0.10~0.15)" >&2; return 2; }
    sedargs+=(-e "s/^clean_edge_corner_radius_m: *[0-9.]+( |\$)/clean_edge_corner_radius_m: $r\\1/")
    PARAM_KEYS+=" clean_edge_corner_radius_m=$r"
    if awk -v x="$r" 'BEGIN { exit !(x != 0) }' && [ "${edge:-0}" -eq 0 ]; then
      echo "CLEAN_CORNER_R=$r 거절: 가장자리 바퀴가 없으면(clean_edge_every 0) 원호는 효과가 없다. CLEAN_EDGE_EVERY=1과 함께 준다" >&2; return 2
    fi
  fi
  for sw in "CLEAN_EDGE_GAP_M:clean_edge_gap_m:0.03:0.06" "CLEAN_EDGE_END_IN_M:clean_edge_end_in_m:0.025:0.10"; do
    IFS=: read -r sn sk lo hi <<< "$sw"
    sv=${!sn:-}
    [ -n "$sv" ] || continue
    grep -Eq "^$sk: *[0-9.]+( |\$)" "$src" || { echo "$sn 거절: $src에 $sk 키가 없다" >&2; return 2; }
    [[ $sv =~ ^[0-9]+(\.[0-9]+)?$ ]] && awk -v x="$sv" -v a="$lo" -v b="$hi" 'BEGIN { exit !(x == 0 || (x >= a && x <= b)) }' \
      || { echo "bad $sn: $sv (0 또는 $lo~$hi)" >&2; return 2; }
    if awk -v x="$sv" 'BEGIN { exit !(x != 0) }' && [ "${edge:-0}" -eq 0 ]; then
      echo "$sn=$sv 거절: 가장자리 바퀴가 없으면(clean_edge_every 0) 효과가 없다. CLEAN_EDGE_EVERY=1과 함께 준다" >&2; return 2
    fi
    sedargs+=(-e "s/^$sk: *[0-9.]+( |\$)/$sk: $sv\\1/")
    PARAM_KEYS+=" $sk=$sv"
  done
  if [ -n "$arms" ]; then
    if [ "$arms" = none ]; then ARMS_ARG=none
    else
      for a in $arms; do
        case $a in arm_left|arm_right|arm_ship) ;; *) echo "bad FAKE_ARMS: $a (none 또는 arm_left arm_right arm_ship)" >&2; return 2 ;; esac
        [[ $seen == *" $a "* ]] && { echo "bad FAKE_ARMS: $a가 두 번" >&2; return 2; }
        seen+="$a "
      done
      if [[ $seen == *" arm_left "* && $seen != *" arm_right "* ]] || [[ $seen == *" arm_right "* && $seen != *" arm_left "* ]]; then
        echo "bad FAKE_ARMS: arm_left와 arm_right는 함께 적는다(fill_basket 서버 하나가 둘을 맡는다)" >&2; return 2
      fi
      ARMS_ARG=$(echo $arms)
    fi
  fi
  sed -E "${sedargs[@]}" "$src" > "$out" || { echo "params 만들기 실패: $out" >&2; return 1; }
  # 줄 단위 확인: 줄 수가 같고, 바뀐 줄은 PARAM_KEYS의 키뿐이며, 그 키마다 요청한 값이 한 번 적혀 있다
  python3 - "$src" "$out" $PARAM_KEYS <<'PY' || { echo "params 줄 확인 실패: $out" >&2; return 1; }
import re, sys
a = open(sys.argv[1], encoding="utf-8").read().splitlines()
b = open(sys.argv[2], encoding="utf-8").read().splitlines()
want = dict(kv.split("=", 1) for kv in sys.argv[3:])
assert len(a) == len(b), (len(a), len(b))
for x, y in zip(a, b):
    if x != y:
        assert y.split(":", 1)[0] in want, y
for k, v in want.items():
    hits = [y for y in b if re.match(rf"{re.escape(k)}: *{re.escape(v)}( |$)", y)]
    assert len(hits) == 1, (k, v, hits)
PY
  PARAM_NOTE="params ${PARAM_KEYS}, 도킹 $DOCK_ARG, 가짜 팔 ${ARMS_ARG:-기본(arm_left arm_right arm_ship)}"
}
