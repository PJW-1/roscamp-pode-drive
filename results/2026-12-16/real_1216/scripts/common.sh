# 12-16 두 대 실물 주문 판 공용 값(plan.md). 키트 · PC 관제 · 로봇이 모두 이 브랜치다.
# PC 설치본: 공용 build_real1216 위에 이 브랜치의 fleet_core만 덧씌운 build_fix1216(그 setup이 build_real1216을 먼저 읽는다)
KIT=$(git -C "$(dirname "${BASH_SOURCE[0]}")" rev-parse --show-toplevel)
D=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); RAW=$D/raw; mkdir -p "$RAW"
LOG=$RAW/run.log
export NAV2FLEET_WS_SETUP=$HOME/ros2camp/build_fix1216/install/setup.bash IPONIC_REPO=$KIT
export PROFILE=$KIT/tools/real_pode/transport_cleaner/demo_1214.conf CLEANER=pode2
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/real_1214/step6/shm16.xml
K=$KIT/tools/real_pode/transport_cleaner
export PATH=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/bin:$PATH  # pode1은 별도 폴더(bin/ssh)
declare -A RH=([pode1]=ifp_1216/ [pode2]=)  # scp가 쓰는 로봇 폴더 앞부분
declare -A IP=([pode2]=192.168.0.201 [pode1]=192.168.0.200)  # 이 판의 두 대만. 다른 로봇은 넣지 않는다
declare -A PORT=([pode2]=4001 [pode1]=4000)
PC_IP=192.168.0.252
export ROBOTS="pode2 pode1"
# 칸: (가) 지금 시연 프로필 그대로, (나) 새 스위치
cell_env() {
  unset KEEP_TIMED PLAN_FAIL_RETRY CLEAN_NAV2_AVOID CLEAN_TRIM_PARKED CLEAN_AVOID_REMEMBER CLEAN_AVOID_NEAR_SHELF CLEAN_AVOID_EDGE CLEAN_AVOID_HOLD CLEAN_AVOID_SWEEP AISLE_FIRST RPP_CENTER  # 셸에 남은 값이 칸에 섞이지 않게
  export RPP_CENTER=1  # 통로 가운데 맞추기: 두 칸 모두 켠다
  case ${1:-} in
    ga) ;;
    na) export AISLE_FIRST=0 KEEP_TIMED=1 PLAN_FAIL_RETRY=1 CLEAN_NAV2_AVOID=true CLEAN_TRIM_PARKED=true CLEAN_AVOID_REMEMBER=true \
      CLEAN_AVOID_NEAR_SHELF=true CLEAN_AVOID_EDGE=true CLEAN_AVOID_HOLD=true CLEAN_AVOID_SWEEP=true ;;
    *) echo "CELL은 ga(지금 시연) 또는 na(새 스위치)"; return 2 ;;
  esac
}
SSH=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
on() { ssh "${SSH[@]}" "pinky@${IP[$1]}" "cd ~/nav2fleet_real || exit 1; $2"; }  # on <로봇> <명령>
say() { echo "$(date +%T) $*" | tee -a "$LOG"; }
pc_env() {  # PC 환경. ros2 명령 터미널은 전체 그래프를 봐야 하므로 SUPER=1 pc_env로 부른다(관제 · 수신은 그냥)
  cd "$KIT" && source tools/real_pode/pc_env.sh > /dev/null || return 1
  [ "${ROS_DOMAIN_ID:-}" = 6 ] || { say "domain ${ROS_DOMAIN_ID:-?}"; return 1; }
}
pc_code() {  # 관제가 쓸 fleet_core의 경로를 찍는다. build_fix1216의 것이 아니거나 이 커밋의 코드와 다르거나 견주지 못하면 1
  local p s; p=$(python3 -c 'import fleet_core, os; print(os.path.dirname(fleet_core.__file__))' 2> /dev/null)
  echo "${p:-fleet_core 없음}"
  [[ $p == "$HOME/ros2camp/build_fix1216/install/"* ]] || return 1
  # 커밋하지 않은 고침이 있으면 기록할 커밋과 코드가 달라진다
  s=$(git -C "$KIT" status --porcelain -- pc/fleet_core/fleet_core) && [ -z "$s" ] || return 1
  # 문서(.md)는 설치되지 않는다
  diff -rq -x __pycache__ -x '*.md' "$KIT/pc/fleet_core/fleet_core" "$p" > /dev/null
}
state() { timeout 15 ros2 topic echo "/$1/state" --qos-reliability best_effort --once --timeout 10 2> /dev/null \
    | sed -n 's/^state: *//p' | head -1 | tr -d "\"' "; }
wait_idle() {  # wait_idle <로봇> <초>
  local end=$((SECONDS + $2)) s=
  while [ $SECONDS -lt $end ]; do s=$(state "$1"); [ "$s" = IDLE ] && { say "$1 IDLE"; return 0; }; sleep 3; done
  say "$1 IDLE 안 됨(마지막 '$s')"; return 1
}
robot_files() {  # robot_files <로봇> <시작 epoch> <받을 폴더>: 그 뒤 로봇에 쓰인 로그 · 주행 설정 · ROS 로그를 모두 받는다(bag은 따로)
  mkdir -p "$3" && ssh "${SSH[@]}" "pinky@${IP[$1]}" "cd ~ || exit 1; { find nav2fleet_real/logs .ros/log -type f -newermt @$2
      find nav2fleet_real/params nav2fleet_real/logs/imu_check.* nav2fleet_ws/src/SOURCE_COMMIT -type f; } 2> /dev/null | sort -u | tar czf - -T -" \
    | tar xzf - -C "$3" && [ -n "$(find "$3" -path '*/params/*' -type f)" ]
}
busy() { on "$1" "ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch|[r]os2 bag|[g]st-launch|[c]pu_log'"; }
ds_up() { [ -e "$RAW/ds.pid" ] && kill -0 "$(cat "$RAW/ds.pid")" 2> /dev/null && return 0
  (cd "$KIT" && exec nohup tools/net/discovery_server.sh 0 > "$RAW/ds.log" 2>&1 < /dev/null) & echo $! > "$RAW/ds.pid"; sleep 3; }
ds_down() { local p; p=$(cat "$RAW/ds.pid" 2> /dev/null) || return 0; kill -TERM $(pgrep -P "$p") "$p" 2> /dev/null; rm -f "$RAW/ds.pid"; }
camera_up() {  # 송출(로봇). 로봇에는 아무것도 깔지 않는다
  [ -e "$RAW/camera_$1.pid" ] && return 0
  nohup ssh -tt "${SSH[@]}" "pinky@${IP[$1]}" "bash -s -- $PC_IP ${PORT[$1]}" \
    < "$KIT/pode/pode_vision/scripts/camera_tx.sh" > "$RAW/camera_$1.log" 2>&1 &
  echo $! > "$RAW/camera_$1.pid"; sleep 5
}
camera_down() {
  [ -e "$RAW/camera_$1.pid" ] && kill -TERM "$(cat "$RAW/camera_$1.pid")" 2> /dev/null
  rm -f "$RAW/camera_$1.pid"; sleep 2
  # 이 PC의 우리 포트로 보내는 송출만 끈다(같은 로봇에서 다른 사람이 켠 송출은 그대로)
  on "$1" "for p in \$(pgrep -f '[g]st-launch-1.0 -v libcamerasrc.*host=$PC_IP port=${PORT[$1]} '); do kill -TERM \$p; done"
}
