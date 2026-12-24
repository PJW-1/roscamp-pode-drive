# source 전용. 사람 회피 실물 시험(12-24)의 공통 값. 로봇과 PC 관제는 같은 커밋(REV)이다
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REV=8dd8a41c7881700b41fc6cd5863a02f9614c28b5          # 개인 저장소 가지 test/it-2026-12-25-dodge
KIT=${KIT_DIR:-$HOME/ros2camp/wt/team-it-dodge}
K=$KIT/tools/real_pode/transport_cleaner
B=$HOME/ros2camp/build_dodge1224                       # PC 관제 빌드
# 통합 시험 터미널에 남은 값이 섞이지 않게 지운다. 그 묶음의 ssh 감싸개(bin/ssh)도 PATH에서 뺀다
unset HOSTS ROBOTS CLEANER OUT VISION_OFF LOC_TRUST DOCK_MODE DOCK_FRONT ALLOW_DOCK_NODE ESTOP_REQUIRED CLEAN_DELAY \
  SWAP_TIMEOUT PARALLEL SUPER RSYNC_RSH FAKE_ARMS FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE \
  PERSON_MOVERS PERSON_TURN LOC_WATCH PASS_MARGIN_M
PATH=$(tr ':' '\n' <<< "$PATH" | grep -v '/it_[0-9]*/bin$' | paste -sd:); export PATH; hash -r
export CONF=$HERE/hosts.conf PROFILE=$K/real_1217.conf
export NAV2FLEET_WS_SETUP=$B/install/setup.bash IPONIC_REPO=$KIT
# robots.sh와 fleet.sh가 같은 값을 받는다(명령행 환경 값이 프로필보다 앞선다). 팔 · 비상정지는 대역
export PERSON_DODGE=1 VISION_LINK=1 IMU_REC=0 VISION_TRACKS=0 ESTOP_STUB=1 FSM_WATCH=0
# 12-25에 더한 기능 넷은 기본 끔. up 앞에 ON="이름 이름"으로 적은 것만 켠다(로봇 쪽 스위치라 up만 쓴다)
NEW="PERSON_MOVERS PERSON_TURN LOC_WATCH PASS_MARGIN_M"
for v in ${ON:-}; do
  case $v in
    PASS_MARGIN_M) export PASS_MARGIN_M=0.04 ;;             # 선 로봇 둘레 4 cm, 청소 로봇만
    PERSON_MOVERS|PERSON_TURN|LOC_WATCH) export "$v=1" ;;
    *) echo "ON에 모르는 이름: $v (쓸 수 있는 것: $NEW)"; exit 2 ;;
  esac
done
# 팀 통합 시험(도메인 6, 서버 11811)과 섞이지 않게 서버와 도메인을 따로 쓴다(사용자 결정 12-23)
PC_IP=192.168.2.252
export DISCOVERY_SERVER=$PC_IP:11812 NET_DOMAIN=16
D=${DATA:-$HERE/out} RAW=${DATA:-$HERE/out}/raw
declare -A ADDR DIR PORT=([pode1]=4000 [pode2]=4001 [pode3]=4002)
ALL=
for pair in $(source "$CONF" && echo "$HOSTS"); do
  r=${pair%%=*} h=${pair#*=}; ALL+="${ALL:+ }$r"; ADDR[$r]=${h%%:*}; DIR[$r]=${h#*:}
done
SSH=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
say() { mkdir -p "$RAW"; echo "$(date +%T) $*" | tee -a "$RAW/run.log"; }
# on <로봇> <명령>: 그 로봇의 새 폴더를 홈으로 삼아 돈다. 폴더가 없으면 홈으로 가지 않고 실패한다
on() { ssh "${SSH[@]}" "${ADDR[$1]}" "export HOME=\"\$HOME/${DIR[$1]}\"; cd ~/nav2fleet_real || exit 1; $2"; }
raw() { ssh "${SSH[@]}" "${ADDR[$1]}" "$2"; }           # 로봇 원래 홈에서(읽기만)
BUSY="ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch|[r]os2 bag|[g]st-launch|[c]pu_log|[c]olcon build'; true"
PC_BUSY='[f]leet_manager_node|[p]c\.launch\.py|[v]ision\.launch\.py|lib/[p]ode_vision/|[r]eal_dock_wait_node|[f]ake_central'
pc_env() {  # 관제는 그냥, ros2 명령은 SUPER=1 pc_env
  cd "$KIT" && source tools/real_pode/pc_env.sh > /dev/null || return 1
  [ "${ROS_DOMAIN_ID:-}" = "$NET_DOMAIN" ] && [ "${ROS_DISCOVERY_SERVER:-}" = "$DISCOVERY_SERVER" ] || { say "도메인 ${ROS_DOMAIN_ID:-?}, 서버 ${ROS_DISCOVERY_SERVER:-?}"; return 1; }
  [[ $(python3 -c 'import fleet_core; print(fleet_core.__file__)') == "$B/install/"* ]] || { say "fleet_core가 $B의 것이 아니다"; return 1; }
}
same_code() {  # PC 코드 · PC 빌드가 REV인지
  [ "$(git -C "$KIT" rev-parse HEAD)" = "$REV" ] && [ -z "$(git -C "$KIT" status --porcelain --untracked-files=no)" ] \
    || { say "PC 코드가 정한 커밋(${REV:0:9})이 아니거나 고친 것이 있다: $KIT"; return 1; }
  [ "$(cat "$B/SOURCE_COMMIT" 2> /dev/null)" = "$REV" ] || { say "PC 빌드가 ${REV:0:9}가 아니다: run.sh pc-build"; return 1; }
}
pid_up() { [ -e "$RAW/$1.pid" ] && kill -0 "$(cat "$RAW/$1.pid")" 2> /dev/null; }
# 뒤에서 도는 명령은 SIGINT를 무시한 채 시작하므로 되돌려 준다
bg() { local n=$1; shift; setsid nohup env --default-signal=INT "$@" > "$RAW/$n.log" 2>&1 < /dev/null & echo $! > "$RAW/$n.pid"; }
bg_down() { local p; p=$(cat "$RAW/$1.pid" 2> /dev/null) || return 0; kill -"${2:-TERM}" -- "-$p" 2> /dev/null || kill -"${2:-TERM}" "$p" 2> /dev/null; rm -f "$RAW/$1.pid"; }
ds_up() { pid_up ds && return 0; bg ds "$KIT/tools/net/discovery_server.sh" 0 "${DISCOVERY_SERVER##*:}"; sleep 3; pid_up ds || { say "통신 서버를 못 띄움: $(tail -1 "$RAW/ds.log")"; return 1; }; }
gst_of() { echo "[g]st-launch-1.0 .*host=$PC_IP port=${PORT[$1]} "; }   # 이 PC의 이 포트로 보내는 송출만
camera_up() {
  raw "$1" "pgrep -f '$(gst_of "$1")'" > /dev/null && return 0
  setsid nohup ssh -tt "${SSH[@]}" "${ADDR[$1]}" "bash -s -- $PC_IP ${PORT[$1]}" < "$KIT/pode/pode_vision/scripts/camera_tx.sh" > "$RAW/camera_$1.log" 2>&1 &
  echo $! > "$RAW/camera_$1.pid"; sleep 5; raw "$1" "pgrep -f '$(gst_of "$1")'" > /dev/null
}
camera_down() { bg_down "camera_$1"; sleep 1; raw "$1" "pkill -TERM -f '$(gst_of "$1")'; [ \$? -le 1 ]"; }
state() { timeout 15 ros2 topic echo "/$1/state" --qos-reliability best_effort --once --timeout 10 2> /dev/null | sed -n 's/^\(state\|battery\): *//p' | head -2 | tr -d "\"'" | paste -sd' '; }
# 모형 확인(run.sh person)에서 못 알아본 로봇 = 비전 · 회피를 뺄 로봇
seen_file() { echo "$D/person/$1.txt"; }
off_of() { local r o=; for r; do grep -q '^미달' "$(seen_file "$r")" 2> /dev/null && o+="${o:+ }$r"; done; echo "$o"; }
