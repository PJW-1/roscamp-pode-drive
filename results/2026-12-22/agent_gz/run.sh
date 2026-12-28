#!/usr/bin/env bash
# 한 판: run.sh <판 이름> <종류 A|B> <자리 번호 1~3> <칸 rule|agent|fake> [view]   (README.md 2절)
#   rule: AGENT_RECOVERY=0 · agent: AGENT_RECOVERY=1 · fake: AGENT_RECOVERY=1 AGENT_FAKE=1(파이프 확인용, 결과로 세지 않음)
# 코드는 SRC(build.sh가 이 가지 + sim.patch를 푼 폴더의 빌드). 설정은 실물 키트(conf.sh · fleet_params.sh)가 real_1217.conf · hosts.conf에서 만든다.
# 비전 대역 고리: VISION_STANDIN_CMD를 주면 관제가 뜬 뒤 로봇마다 "$VISION_STANDIN_CMD <로봇>"을 띄운다(사람 트랙이 들어오면 씀, 지금은 비움)
# 고르는 판(results/2026-12-22/agent_pick)은 PICK="P1 P2 ..."를 준다: 주문 파일 · 넣는 도구 · 판정이 그 폴더 것이 되고, 차례가 끝나면 판을 끝낸다.
#   hand 칸(손으로 짠 행동)은 PICK이 있을 때만 된다. 안 주면 앞 판과 같다
#   back 칸(10 cm 후진 규칙, AGENT_RECOVERY=0)과 moves 칸(정해 둔 움직임에서 고르는 규칙, 모델 없음)도 PICK이 있을 때만 된다(results/2026-12-23/tight_spots).
#   rl 칸(탈출 RL만, 모델 없음)과 choose 칸(10 cm 후진 먼저 → AI가 고름, 탈출 RL도 고를 수 있음)도 PICK이 있을 때만 된다(results/2026-12-23/backup_then_ai).
#   PICK_CASES에 후보 파일을 주면 그것을 쓴다
# 새 비교 판(README.md 8절)은 CMP="P4 P1 ..."를 준다: 종류 A · B의 주문을 12건으로 늘린 파일을 쓰고, 고장은 고르는 판의 것(pick.py)을 차례로 넣는다.
#   주문이 다 끝나도 넣은 고장은 치울 때까지 기다린다
# 운반 로봇 한두 대를 막힌 자리에서 시작하는 판(results/2026-12-24/two_pode)은 SCENE=two|one|pair|north|south를 준다(north · south는 pair에 상자 하나만 더한 것이라 스위치가 pair와 같다. pair: 두 로봇을 함께 움직이는 agent_pair를 켜고, 이 장면만 판단 시한을 첫 답 25초 + 다시 고를 때마다 15초로 준다): 로봇 · 상자 · 주문이 그 폴더의 것이고 청소 로봇이 없다.
#   종류 · 자리 번호는 쓰지 않는다(A 1). FILM=1이면 천장 카메라로 녹화한다(film.mp4). AI 기억은 판마다 비운다
# 무거운 작업 잠금 둘(.heavy_run.lock, .heavy_run.lock2)을 판마다 함께 쥔다: Gazebo는 한 번에 하나
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
export SRC=${SRC:-$HOME/gg_build/agentgz/src}
ROOT=${GZ_OUT:-$HOME/gz_runs/agentgz}; NAME=$1; KIND=$2; LAYOUT=$3; ARM=$4; GUI=false; RVIZ=none
[ "${5:-}" = view ] && GUI=true RVIZ=fleet
OUT=$ROOT/$NAME
[ -n "$NAME" ] && [[ $KIND =~ ^[AB]$ ]] && [[ $LAYOUT =~ ^[1-3]$ ]] && [[ $ARM =~ ^(rule|agent|fake)$ || ( $ARM =~ ^(hand|back|moves|rl|choose)$ && -n ${PICK:-}${SCENE:-} ) ]] \
  || { echo "usage: run.sh <name> <kind A|B> <layout 1..3> <arm rule|agent|fake> [view]"; exit 2; }
SCEN=$HERE/gz_v7_$([ -n "${CMP:-}" ] && echo 12 || echo 6)$(echo "$KIND" | tr AB ab).yaml
INJECT=("$HERE/inject.py" "$KIND"); PICK_DIR=$(dirname "$HERE")/agent_pick
[ -z "${PICK:-}" ] || [ -z "${CMP:-}" ] || { echo "give PICK or CMP, not both"; exit 2; }
[ -z "${CMP:-}" ] || INJECT=("$PICK_DIR/pick.py" --plan "$CMP")
[ -z "${PICK:-}" ] || { SCEN=$PICK_DIR/gz_v7_pick.yaml; INJECT=("$PICK_DIR/pick.py" --plan "$PICK"); }
TWO=$(readlink -f "$HERE/../../2026-12-24/two_pode"); BOTS=(pode1 pode2 pode3); CLEANERS=pode3; BELIEVED=; START_AT=
if [ -n "${SCENE:-}" ]; then
  [ -z "${PICK:-}${CMP:-}" ] && [[ $SCENE =~ ^(one|two|pair|north|south)$ ]] && [[ $ARM =~ ^(rule|hand|choose)$ ]] || { echo "SCENE is one, two, pair, north or south, without PICK and CMP, arm rule|hand|choose"; exit 2; }
  SCEN=$TWO/$SCENE.yaml; INJECT=("$TWO/scene.py" "$SCEN"); CLEANERS=; BELIEVED=$(python3 "$TWO/scene.py" --believed "$SCEN") && START_AT=$(python3 "$TWO/scene.py" --starts "$SCEN") || exit 2
  BOTS=(pode1); [ "$SCENE" = one ] || BOTS+=(pode2)
fi
[ ! -e "$OUT" ] || { echo "$OUT already there"; exit 2; }
exec 7>>"$HOME/ros2camp/.heavy_run.lock" 6>>"$HOME/ros2camp/.heavy_run.lock2"
echo "waiting for the heavy locks $(date +%T)"; flock 7; flock 6; echo "locks taken $(date +%T)"
if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "another Gazebo is running without the lock:"; pgrep -af "gz sim|ros2 launch" | cut -c1-160; exit 3; fi
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$SRC/install/local_setup.bash" || exit 1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION
export ROS_DOMAIN_ID=${AGZ_DOMAIN:-62} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GALLIUM_DRIVER=d3d12 GZ_PARTITION=agentgz_$$
# 칸 스위치는 실물처럼 명령행 환경으로 준다(conf.sh가 프로필보다 앞세운다). 룰 칸과 에이전트 칸은 AGENT_RECOVERY 하나만 다르다
mkdir -p "$ROOT"
TOP=$(readlink -f "$HERE/../../..")
# 판 도구(faultlib.py)는 이 가지의 지도를 읽고 관제 · Gazebo는 빌드의 지도를 쓴다: 다르면 대기 지점 · 고정 경로가 어긋난다
cmp "$TOP/pc/fleet_core/fleet_core/data/fleet_map_v7.yaml" "$(python3 -c 'from fleet_core.fleet_map.fleet_map import DATA; print(DATA)')/fleet_map_v7.yaml" || { echo "the build has another map: rebuild"; exit 1; }
export AGENT_MEMORY=$ROOT/agent_memory.jsonl AGENT_RUN_ID=$NAME AGENT_FAKE=0
case $ARM in rule | back) export AGENT_RECOVERY=0 ;; moves | rl) export AGENT_RECOVERY=1 AGENT_FAKE=1 AGENT_MEMORY=$OUT/agent_memory.jsonl ;; choose | agent) export AGENT_RECOVERY=1 AGENT_ENV_DIR=${AGENT_ENV_DIR:-$TOP} ;; fake) export AGENT_RECOVERY=1 AGENT_FAKE=1 ;;
  hand) export AGENT_RECOVERY=1 AGENT_FAKE=1 AGENT_HAND_FILE=$OUT/hand.json AGENT_MEMORY=$OUT/agent_memory.jsonl ;; esac
[ -z "${SCENE:-}" ] || export AGENT_MEMORY=$OUT/agent_memory.jsonl
# 실물 키트와 같은 차례로 읽는다: 설정 파일(청소 2바퀴) 다음에 프로필
KIT=$SRC/tools/real_pode/transport_cleaner
export CONF=$SRC/results/2026-12-17/real_3robot/hosts.conf PROFILE=$KIT/real_1217.conf
source "$KIT/conf.sh" || exit 1; source "$KIT/fleet_params.sh" || exit 1
# 에이전트 칸: 꾸러미 · 키를 실물 키트와 같은 함수로 확인한다(이 가지의 것. 빌드보다 새로울 수 있다). .env의 폴더는 AGENT_ENV_DIR(비면 이 가지 맨 위)
source "$TOP/tools/real_pode/transport_cleaner/agent_env.sh" || exit 1; agent_ready "${AGENT_ENV_DIR:-$TOP}" || exit 1
# 프로필의 로봇 쪽 스위치가 아래 시뮬 인자와 같은지 본다(바뀌면 시뮬 인자도 고쳐야 한다)
got="$NAV_CTL/${NAV_PLANNER:-}/${LOCAL_INFLATION:-}/$AISLE_FIRST$KEEP_TIMED$PLAN_FAIL_RETRY$RPP_CENTER$KEEPOUT_ESCAPE$CLEANER_NAV$POSE_HOLD$EKF$SCAN_DESKEW/$AMCL_ALPHA/${CLEANER_PLAN_KEEP:-}/$CLEAN_MAX_LAPS/${NAV_PROGRESS_S:-}/${MPPI_REGEN:-}/${EARLY_YIELD:-}${AMCL_REFRESH:-}${VISION_LINK:-}"
want="a3g/smac2d//011111100/0.05//2/3.0/0/111"
[ "$got" = "$want" ] || { echo "real profile changed: $got (want $want)"; exit 1; }
# scan_filter:=false(12-24 사용자 지시): 실물 키트에는 costmap에서 진열대 · 벽 옆 점을 지우는 거르개(narrow_strips)가 없다. 그 앞 판들은 켠 채 돌았다
# VISION_LINK=1은 시뮬에서 끈다(카메라 · 검출이 없다. 12-18 판과 같음, README 2.6). 비전 대역이 들어오면 두 칸 모두 켠다
DRIVE="goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g cleaner_goal_controller:=true plan_keep_timed:=true cleaner_plan_keep:=false
  scan_filter:=false fsm_plan_fail_retry:=true rpp_center:=true keepout_escape:=true fsm_hold_last_pose:=true fsm_early_yield:=true fsm_amcl_refresh:=true cmd_gate:=true"
# launch는 청소 로봇이 없으면 라이다 잡음을 0.02 m로 넣는다(있으면 0.003). 장면 판도 앞 비교 판과 같은 0.003으로 돈다(실물에서 잰 값은 0.001 ~ 0.002)
[ -z "${SCENE:-}" ] || DRIVE+=" lidar_noise:=0.003"
# 실물 robots.sh와 같게: AGENT_RECOVERY=1이면 운반 로봇에 AGENT_GUARD(에이전트의 곧은 이동만 충돌 검사)를 켠다
GUARD_LIVE=(); [[ $ARM =~ ^(rule|back)$ ]] || { DRIVE+=" agent_guard:=true"
  GUARD_LIVE=("pode_fsm guarded_controller_id" "controller_server FollowPathGuarded.use_collision_detection"); }
[[ ! $ARM =~ ^(rl|choose)$ ]] || { DRIVE+=" agent_escape:=true"
  GUARD_LIVE+=("pode_fsm escape_controller_id" "controller_server FollowPathRLEscape.policy"); }
# 에이전트의 움직임만 로봇의 충돌 검사를 바꾼다(pode_touch_guard, 12-24 사용자 결정). 규칙 칸에는 켜지 않는다
[[ ! $ARM =~ ^(hand|choose)$ ]] || { DRIVE+=" agent_touch:=true"
  GUARD_LIVE+=("pode_fsm guarded_backup_action" "pode_fsm guarded_reverse_controller_id" "behavior_server backup_guarded.plugin")
  for c in FollowPathGuarded FollowPathReverseGuarded; do GUARD_LIVE+=("controller_server $c.plugin" "controller_server $c.touch_look_s"); done; }
mkdir -p "$OUT" && cd "$OUT" || exit 1
if [ -n "${SCENE:-}" ]; then cp "$SCEN" scene.yaml && python3 "$TWO/scene.py" --scenario "$SCEN" > scenario.yaml || exit 1; else cp "$SCEN" scenario.yaml; fi
{ if [ -n "${SCENE:-}" ]; then echo "{size_m: [0.14, 0.09, 0.25], boxes: {}}"; else python3 "$HERE/layout.py" "$LAYOUT"; fi; } > obstacles.yaml && python3 "$HERE/nav_values.py" "$AMCL_ALPHA" nav.yaml &&
  python3 "$HERE/nav_after.py" "${NAV_PROGRESS_S:-}" "${MPPI_REGEN:-}" "${NAV_PLANNER:-}" after.yaml > after.txt &&
  make_params "$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$OUT/fleet_params.yaml" 2> params.txt || { cat params.txt after.txt; exit 1; }
echo "$PARAM_KEYS" | tr ' ' '\n' >> params.txt
# hand 칸은 한 판에 고장이 열 번 넘게 들어가므로 판단 상한(기본 20, 가짜 판단도 센다)에 걸리지 않게 한다
[ "$ARM" != hand ] || sed -i "s/^agent_call_cap: 20 /agent_call_cap: 900 /" fleet_params.yaml && { [ "$ARM" != hand ] || grep -q "^agent_call_cap: 900" fleet_params.yaml; } || { echo "agent_call_cap not set"; exit 1; }
# 에이전트 판단 기록(모델에 보낸 상태 · 거절된 도구와 까닭)은 판 폴더에 남긴다
sed -i "s|^agent_log_path: \"\" |agent_log_path: \"$OUT/agent_log.jsonl\" |" fleet_params.yaml; grep -qF "agent_log_path: \"$OUT/agent_log.jsonl\"" fleet_params.yaml || { echo "agent_log_path not set: rebuild"; exit 1; }
# 칸의 스위치는 칸마다 여기서 적는다(빌드의 yaml 값에 기대지 않는다)
if [ -n "${PICK:-}${SCENE:-}" ]; then
  declare -A sw=([plan_fail_backup_m]=0 [agent_by_rule]=false [agent_back_first_m]=0 [agent_rl_only]=false [agent_rl_policy]='""' [agent_touch]=false [agent_pair]=false [agent_more_s]=0)
  # 모델에 지금 상황을 숫자로 알려 준다(results/2026-12-28/agent_facts). FACTS를 안 주면 끈다. 이 값이 없는 옛 빌드는 그대로 둔다
  ! grep -q "^agent_facts:" fleet_params.yaml || sw[agent_facts]=false
  [ -z "${FACTS:-}" ] || sw[agent_facts]=true
  case $ARM in back) sw[plan_fail_backup_m]=0.10 ;; moves) sw[agent_by_rule]=true ;; rl) sw[agent_rl_only]=true sw[agent_rl_policy]=store_arena_escape_E1 ;;
    hand) sw[agent_touch]=true ;; choose) sw[agent_back_first_m]=0.10 sw[agent_rl_policy]=store_arena_escape_E1 sw[agent_touch]=true ;; esac
  [[ ! ${SCENE:-} =~ ^(pair|north|south)$ ]] || [ "$ARM" = rule ] || { sw[agent_pair]=true sw[agent_timeout_s]=25.0 sw[agent_more_s]=15.0; }
  for k in "${!sw[@]}"; do sed -i -E "s/^$k: \S+ /$k: ${sw[$k]} /" fleet_params.yaml; grep -qF "$k: ${sw[$k]} " fleet_params.yaml || { echo "$k is not ${sw[$k]}: rebuild"; exit 1; }; done
fi
grep -q "^agent_recovery: $([[ $ARM =~ ^(rule|back)$ ]] && echo false || echo true)" fleet_params.yaml || { echo "agent_recovery not set for $ARM"; exit 1; }
# 옛 빌드의 fleet_params.sh는 AGENT_ENV_DIR을 모른다: .env 자리가 관제에 닿지 않으면 키를 넣고도 가짜로 돈다
[[ ! $ARM =~ ^(agent|choose)$ ]] || grep -qF "agent_env_dir: \"$AGENT_ENV_DIR\"" fleet_params.yaml || { echo "agent_env_dir is not $AGENT_ENV_DIR: rebuild"; exit 1; }
echo "$NAME kind $KIND layout $LAYOUT arm $ARM gui $GUI built $(cat "$SRC/install/.built_head") script $(cat $(ls "$HERE"/*.py | grep -v /compare.py) "$HERE"/*.sh "$HERE"/*.yaml | sha1sum | cut -c1-10)$([ -z "${PICK:-}${CMP:-}" ] || echo " pick $(cat "$PICK_DIR"/*.py "$PICK_DIR"/*.yaml ${PICK_CASES:+"$PICK_CASES"} | sha1sum | cut -c1-10)")${CMP:+ cmp ${CMP// /+}}${SCENE:+ scene $SCENE $(cat "$TWO"/*.py "$TWO"/*.yaml | sha1sum | cut -c1-10)} start $(date -Is)" | tee -a "$ROOT/runs.txt" meta.txt
# 넣었는데 아직 치우지 않은 고장이 있는가(판 폴더에서)
fault_open() { awk '/"what": "injected"/ {o = 1} /"what": "cleared"/ {o = 0} END {exit !o}' faults.jsonl 2> /dev/null; }
stop_group() { [ -n "$1" ] || return 0; kill -INT -- "-$1" 2>/dev/null; for _ in $(seq 25); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
               kill -TERM -- "-$1" 2>/dev/null; sleep 5; kill -KILL -- "-$1" 2>/dev/null; }
# 녹화기는 TERM으로 끝낸다: 셸이 뒤에서 띄운 프로그램은 INT를 무시하고 시작해, INT로는 판마다 300 s를 기다렸다. TERM에도 파일을 닫고 압축한다
stop_bag() { [ -n "${bag:-}" ] || return 0; kill -TERM -- "-$bag" 2>/dev/null; for _ in $(seq 300); do kill -0 "$bag" 2>/dev/null || return 0; sleep 1; done; kill -KILL -- "-$bag" 2>/dev/null; }
setsid python3 "$HERE/cmd_gate.py" "${BOTS[@]}" > gate.log 2>&1 7>&- 6>&- & gate=$!
setsid ros2 bag record -s mcap -o "$OUT/bag" --compression-mode file --compression-format zstd \
  -e '^/pode[123]/(plan|plan_kept|move_plan|cmd_vel|amcl_pose|state|sim/truth|global_costmap/costmap|initialpose)$|^/central/events$|^/agent_gz/freeze$' > bag.log 2>&1 7>&- 6>&- & bag=$!
setsid ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:="$OUT/scenario.yaml" sim_dock_stub:=true ${CLEANERS:+cleaners:=$CLEANERS} ${BELIEVED:+amcl_start_offset:="$BELIEVED"} ${START_AT:+start_at:="$START_AT"} \
  gui:=$GUI rviz:=$RVIZ monitor:=false fleet_record:=true nav_log_level:=info fleet_params_file:="$OUT/fleet_params.yaml" \
  nav_overrides:="$OUT/nav.yaml" transport_nav_after:="$OUT/after.yaml" result_dir:="$OUT" $DRIVE > launch.log 2>&1 7>&- 6>&- & lau=$!
mon=; inj=; vis=; live=; echo "launch $lau bag $bag gate $gate" > pids.txt
trap 'echo "signal: stopping"; stop_group "$inj"; stop_group "$mon"; for v in $vis; do stop_group $v; done; [ -z "$live" ] || kill "$live" 2>/dev/null; stop_group $lau; stop_bag; stop_group $gate; exit 130' INT TERM HUP
python3 "$HERE/place.py" "$OUT" 90 > place.txt 2>&1 || { echo "no obstacles"; cat place.txt; stop_group $lau; stop_bag; stop_group $gate; exit 1; }
t0=$(date +%s); end=""; done_at=
while kill -0 $lau 2>/dev/null; do
  now=$(date +%s); avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo); echo "$((now - t0)) $avail" >> mem.txt
  if [ -z "$mon" ] && grep -q "fleet_manager_node-[0-9]*\]: process started" launch.log; then
    setsid python3 "$HERE/monitor_laps.py" --ros-args -r __node:=scenario_monitor -p use_sim_time:=true -p map_file:=v7 \
      -p scenario_file:="$OUT/scenario.yaml" -p params_file:="$OUT/fleet_params.yaml" -p result_dir:="$OUT" > monitor.log 2>&1 7>&- 6>&- & mon=$!
    setsid python3 "${INJECT[0]}" "$OUT" "${INJECT[@]:1}" > inject.log 2>&1 7>&- 6>&- & inj=$!
    if [ -n "${VISION_STANDIN_CMD:-}" ]; then
      for r in "${BOTS[@]}"; do setsid $VISION_STANDIN_CMD $r > "vision_$r.log" 2>&1 7>&- 6>&- & vis="$vis $!"; done
    fi
    echo "monitor $mon inject $inj vision$vis" >> pids.txt; echo "fleet started at $((now - t0)) s"
    # 운반 로봇 · 청소 로봇에 실제로 뜬 진행 검사 · 계획기 값(유효 판 조건, README 2.6). 1분 안에 끝난다(live_params.py)
    ( sleep 20; exec timeout -k 5 90 python3 "$HERE/live_params.py" "$(IFS=,; echo "${BOTS[*]}")" "controller_server progress_checker.plugin" "controller_server progress_checker.movement_time_allowance" \
        "planner_server GridBased.plugin" "planner_server GridBased.cost_travel_multiplier" "${GUARD_LIVE[@]}" ) > live_params.txt 2> live_params.log 7>&- 6>&- & live=$!
  fi
  [ $((now - t0)) -lt "${top:-0}" ] || { top=$((now - t0 + 60)); echo "$((now - t0)) s $(grep -E '^(AnonPages|Shmem|SUnreclaim|Cached):' /proc/meminfo | tr -s ' \n' ' ')"; ps -eo rss=,args= --sort=-rss | head -8 | cut -c1-120; } >> top.txt
  [ "$avail" -lt 1800 ] && { end="MEMSTOP $avail MB"; break; }
  [ $((now - t0)) -ge "${RUN_MAX_S:-2400}" ] && { end="${RUN_MAX_S:-2400} s limit"; break; }
  [ -n "${PICK:-}${SCENE:-}" ] && grep -q '"schedule_done"' faults.jsonl 2>/dev/null && { end="finished"; break; }
  [ -z "$mon" ] && [ $((now - t0)) -ge 240 ] && { end="fleet did not start in 240 s"; break; }
  if [ -n "$mon" ] && ! kill -0 "$mon" 2>/dev/null; then
    [ -n "$done_at" ] || { done_at=$now; echo "monitor ended at $((now - t0)) s: $(grep -oE 'scenario (PASS|FAIL).*' monitor.log | cut -c1-120)"; }
    more=$([ $GUI = true ] && echo 40 || echo 3)
    [ -z "${SCENE:-}" ] || more=240  # 장면은 scene.py가 끝을 정한다. 주문이 먼저 끝나도 기다린다
    # 넣은 고장이 남아 있으면 그것을 처음 본 때부터 200 s: 막힘을 보는 30 s + 푸는 상한 120 s + 치우기, 실시간 비 0.9까지
    if [ -n "${CMP:-}" ] && fault_open; then open_at=${open_at:-$now}; more=$((open_at - done_at + 200)); else open_at=; fi
    [ $((now - done_at)) -ge "$more" ] && { end="finished"; break; }
  fi
  sleep 1
done
[ -n "$end" ] || end="launch died"
echo "end: $end $(date -Is)" | tee -a meta.txt "$ROOT/runs.txt"
# 일찍 끝난 판도 값을 다 적은 뒤에 끈다: 로봇이 바로 격리돼 짧게 끝난 판만 무효가 되면 못 푼 판을 골라 버리게 된다
[ -z "$live" ] || wait "$live"
# 실제로 뜬 거르개 노드의 수(실물에는 없다. 0이어야 한다)와 관제가 읽은 시한
{ echo "scan_filter_nodes $(grep -cE 'scan_filter[^ ]*: process started' launch.log)"; grep -E "^agent_(timeout_s|more_s|recovery|log_path|touch|pair|facts|model):" fleet_params.yaml | sed 's/ *#.*//'; } > applied.txt
stop_group "$inj"; for v in $vis; do stop_group $v; done; stop_group "$mon"; stop_group $lau
stop_bag; stop_group $gate; sleep 5
pgrep -af "gz sim|parameter_bridge|ros2 bag" | cut -c1-140
[ -z "${SCENE:-}" ] || { python3 "$TWO/judge2.py" "$OUT" 2>&1 | tee pick_judge.txt; exit 0; }
[ -z "${PICK:-}" ] || { python3 "$PICK_DIR/pick_judge.py" "$OUT" 2>&1 | tee pick_judge.txt; exit 0; }
python3 "$HERE/judge.py" "$OUT" > judge.txt 2>&1; tail -n 1 judge.txt | cut -c1-600
[ -z "${CMP:-}" ] || { python3 "$PICK_DIR/pick_judge.py" "$OUT" 2>&1 | tee pick_judge.txt; exit 0; }
python3 "$HERE/fault_judge.py" "$OUT" > fault_judge.txt 2>&1; tail -n 20 fault_judge.txt
