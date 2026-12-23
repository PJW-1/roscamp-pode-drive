# source 전용. 3대 실물 판 공용 값(../plan.md). 로봇 · PC 관제가 모두 이 브랜치의 같은 커밋이다
KIT=$(git -C "$(dirname "${BASH_SOURCE[0]}")" rev-parse --show-toplevel)
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
K=$KIT/tools/real_pode/transport_cleaner
export CONF=$HERE/hosts.conf PROFILE=$K/real_1217.conf
B=$HOME/ros2camp/build_real1217   # PC 관제 빌드(run.sh pc-build)
export NAV2FLEET_WS_SETUP=$B/install/setup.bash IPONIC_REPO=$KIT
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/real_1214/step6/shm16.xml
PC_IP=192.168.2.252
# 팀 통합 시험(서버 11811, 실물 팔 · central)과 섞이지 않게 서버와 도메인을 따로 쓴다(사용자 결정 12-23)
export DISCOVERY_SERVER=$PC_IP:11812 NET_DOMAIN=16
# 기록은 따로 된 가지에 모은다(큰 bag이 코드 가지에 섞이지 않게). 작업 폴더는 없으면 만든다
DATA=${DATA:-$HOME/ros2camp/wt/data-real-1217} DATA_BRANCH=data/real-1217-3robot
D=$DATA/results/2026-12-17/real_3robot RAW=$D/raw
HOSTS=$(env -u HOSTS bash -c 'source "$1" && echo "$HOSTS"' _ "$CONF"); export HOSTS
declare -A ADDR DIR PORT=([pode1]=4000 [pode2]=4001 [pode3]=4002)
ROBOTS=
for pair in $HOSTS; do
  r=${pair%%=*} h=${pair#*=}; ROBOTS+="${ROBOTS:+ }$r"; ADDR[$r]=${h%%:*}; DIR[$r]=
  [[ $h == *:* ]] && DIR[$r]=${h#*:}/
done
export ROBOTS
SSH=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
say() { mkdir -p "$RAW"; echo "$(date +%T) $*" | tee -a "$RAW/run.log"; }
# on <로봇> <명령>: 그 로봇의 우리 실행 묶음 폴더에서 돈다. 폴더가 따로 있으면 그 폴더가 홈이다. 없으면 홈으로 가지 않고 실패한다
on() {
  local d=${DIR[$1]}
  ssh "${SSH[@]}" "${ADDR[$1]}" "${d:+export HOME=\"\$HOME/${d%/}\"; }cd ~/nav2fleet_real || exit 1; $2"
}
busy() { on "$1" "ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch|[r]os2 bag|[g]st-launch|[c]pu_log'"; }
data_tree() {  # 기록 가지의 작업 폴더
  [ -e "$DATA/.git" ] || git -C "$KIT" worktree add -q -b "$DATA_BRANCH" "$DATA" HEAD 2> /dev/null \
    || git -C "$KIT" worktree add -q "$DATA" "$DATA_BRANCH" || { echo "기록 폴더를 못 만듦: $DATA"; return 1; }
  mkdir -p "$RAW" "$D/fleet" "$D/robot"
}
clean_tree() { [ -z "$(git -C "$KIT" status --porcelain --untracked-files=no)" ] || { echo "커밋 안 한 변경이 있다: $KIT"; return 1; }; }
PC_SRC="pc sim interfaces pode/pode_vision pode/pode_dock"   # PC에서 도는 코드
pc_code() {  # PC 관제 빌드가 이 커밋의 코드인지. 빌드한 커밋을 찍는다
  local c; c=$(cat "$B/SOURCE_COMMIT" 2> /dev/null); echo "${c:-PC 빌드 없음}"
  # shellcheck disable=SC2086
  [ -n "$c" ] && clean_tree && git -C "$KIT" diff --quiet "$c" HEAD -- $PC_SRC ':!*.md'
}
pc_env() {  # ros2 명령 터미널은 전체 그래프를 봐야 하므로 SUPER=1 pc_env로 부른다(관제 · 수신은 그냥)
  cd "$KIT" && source tools/real_pode/pc_env.sh > /dev/null || return 1
  [ "${ROS_DOMAIN_ID:-}" = "$NET_DOMAIN" ] && [ "${ROS_DISCOVERY_SERVER:-}" = "$DISCOVERY_SERVER" ] || { say "domain ${ROS_DOMAIN_ID:-?}, 서버 ${ROS_DISCOVERY_SERVER:-?}"; return 1; }
  [[ $(python3 -c 'import fleet_core; print(fleet_core.__file__)') == "$B/install/"* ]] || { say "fleet_core가 $B의 것이 아님"; return 1; }
}
state() { timeout 15 ros2 topic echo "/$1/state" --qos-reliability best_effort --once --timeout 10 2> /dev/null \
    | sed -n 's/^state: *//p' | head -1 | tr -d "\"' "; }
pid_up() { [ -e "$RAW/$1.pid" ] && kill -0 "$(cat "$RAW/$1.pid")" 2> /dev/null; }
# 뒤에서 도는 명령은 SIGINT를 무시한 채 시작하므로 되돌려 준다(INT로 끝나야 bag이 닫히고 launch가 노드를 내린다)
bg() { local n=$1; shift; setsid nohup env --default-signal=INT "$@" > "$RAW/$n.log" 2>&1 < /dev/null & echo $! > "$RAW/$n.pid"; }  # bg <이름> <명령...>
bg_down() { local p; p=$(cat "$RAW/$1.pid" 2> /dev/null) || return 0; kill -"${2:-TERM}" -- "-$p" 2> /dev/null || kill -"${2:-TERM}" "$p" 2> /dev/null; rm -f "$RAW/$1.pid"; }
ds_up() { pid_up ds && return 0; bg ds "$KIT/tools/net/discovery_server.sh" 0 "${DISCOVERY_SERVER##*:}"; sleep 3; }
camera_up() {  # 송출(로봇). 로봇에는 아무것도 깔지 않는다
  pid_up "camera_$1" && return 0
  setsid nohup ssh -tt "${SSH[@]}" "${ADDR[$1]}" "bash -s -- $PC_IP ${PORT[$1]}" \
    < "$KIT/pode/pode_vision/scripts/camera_tx.sh" > "$RAW/camera_$1.log" 2>&1 &
  echo $! > "$RAW/camera_$1.pid"; sleep 5
}
VPY=${VISION_PYTHON:-$HOME/vision_venv/bin/python3}   # 검출 노드를 돌릴 파이썬(vision.sh 기본과 같다)
has_vision_msgs() { on "$1" '[ -d /opt/ros/jazzy/share/vision_msgs ] || [ -d ~/nav2fleet_ws/install/vision_msgs ]'; }
vision_off() {  # 비전을 뺄 로봇: 모형을 본 기록(run.sh person)이 없거나, vision_msgs가 없는 로봇. 까닭은 stderr로
  # PERSON_SKIP=1: 모형 확인을 건너뛰고 비전을 켠다(사용자 결정 12-23)
  local r out=
  for r in $ROBOTS; do
    if [ "${PERSON_SKIP:-}" != 1 ] && ! grep -q 'person 보임' "$D/person/$r.txt" 2> /dev/null; then echo "$r: 모형을 본 기록이 없다 → 비전 뺌" >&2; out+=" $r"
    elif ! has_vision_msgs "$r"; then echo "$r: vision_msgs가 없다(로봇에는 깔지 않는다) → 비전 뺌" >&2; out+=" $r"; fi
  done
  echo "${out# }"
}
camera_down() {
  bg_down "camera_$1"; sleep 2
  # 이 PC의 우리 포트로 보내는 송출만 끈다
  on "$1" "for p in \$(pgrep -f '[g]st-launch-1.0 -v libcamerasrc.*host=$PC_IP port=${PORT[$1]} '); do kill -TERM \$p; done"
}
robot_files() {  # robot_files <로봇> <시작 epoch> <받을 폴더>: 그 뒤 로봇에 쓰인 로그 · 주행 설정 · ROS 로그(bag은 따로)
  mkdir -p "$3" && on "$1" "cd ~ || exit 1; { find nav2fleet_real/logs .ros/log -type f -newermt @$2
      find nav2fleet_real/params nav2fleet_real/logs/imu_check.* nav2fleet_ws/src/SOURCE_COMMIT -type f; } 2> /dev/null | sort -u | tar czf - -T -" \
    | tar xzf - -C "$3" && [ -n "$(find "$3" -path '*/params/*' -type f)" ]
}
