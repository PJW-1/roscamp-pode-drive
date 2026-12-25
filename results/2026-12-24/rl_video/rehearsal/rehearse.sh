#!/usr/bin/env bash
# run.sh의 모든 단계를 로봇 없이 해 본다. 도메인 76, localhost 안에서만 돈다. 먼저 build_pc.sh를 한 번 돌린다
#   rehearse.sh deploy   가짜 홈에 배포 · 빌드(처음 1분 30초쯤). 깊은 곳 링크를 거절하는지도 본다
#   rehearse.sh prep     같은 것을 run.sh prep으로
#   rehearse.sh drive    띄우기 → 출발 → 정지를 다섯 경우로(5분쯤)
#   rehearse.sh film     run.sh film을 아홉 경우로(9분쯤)
source "$(dirname "$(readlink -f "$0")")/env.sh"; K=$RLV_SCRIPTS
export PATH=$RH/bin:$PATH RLV_DATA=$RLV_TMP/data RLV_SERVER=off RLV_DOMAIN=76
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_DOMAIN_ID
pro=~/pinky_pro; [ -d "$pro" ] || pro=~/pinky_deps_ws   # 로봇의 pinky_pro 구실
D=$RLV_TMP/home/ifp_rl1224 H=$RLV_TMP/home/ifp_rl1224/nav2fleet_real
r() { echo "##### $*"; "$K/run.sh" "$@"; echo "rc $?"; }
tty() { python3 "$RH/ptyrun.py" "$1" "$K/run.sh" go; }   # 가짜 터미널에서 go. $1초 뒤 Ctrl+C
only=${2:-}   # film 뒤에 "F7 F8"처럼 주면 그것만
home() {  # 배포한 가짜 홈의 start.sh를 Gazebo를 띄우는 것으로 바꾼다
  export RLV_NS=pode1; rm -rf "$RLV_TMP/data/robot" "$H/bags" "$H/logs"; cp "$RH/stub_start.sh" "$H/start.sh"; chmod +x "$H/start.sh"
  l="export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"; grep -qx "$l" "$H/net.sh" || echo "$l" >> "$H/net.sh"   # 녹화기도 PC 안에서만
  [ "$(command -v ssh)" = "$RH/bin/ssh" ] || { echo "가짜 ssh가 아니다"; exit 2; }
  "$RH/local_only.sh" & w=$!; trap 'kill $w 2> /dev/null' EXIT; }
end() { kill $w; wait $w 2> /dev/null; trap - EXIT; echo "##### 통신 범위"; cat "$RLV_TMP/data/local_only.txt"; }
film() { [ -z "$only" ] || [[ " $only " == *" $1 "* ]] || return 0; echo "##### film $1: $2"; KEYS=$3 python3 "$RH/filmrun.py" "$K/run.sh" film "$1"; sleep "${SETTLE:-0}"; pgrep -f "[g]z sim" > /dev/null && { echo "!! Gazebo가 남았다"; kill -INT -- "-$(cat "$H/logs/launch.pid")"; }; sleep 5; }
case ${1:-} in
  prep) rm -rf "$D"; mkdir -p "$RLV_TMP/home"; ln -sfn "$pro" "$RLV_TMP/home/pinky_pro"; r prep ;;
  film)
    home; go='Enter를 누르면 출발' run='출발 3'; fix="\$python3 '$RH/place.py' fix > /dev/null 2>&1"
    set +u; source /opt/ros/jazzy/setup.bash; export GZ_PARTITION=rl_fake   # place.py fix가 쓴다
    STUB_SHIFT="0.05 0" film F1 "상자 2가 동쪽 5 cm: 다름을 보여 주고, 고치면 도착까지. 묻기 전에 친 Enter로는 출발하지 않는다" \
      "뜨기를 기다린다|1|enter"$'\n'"다시 본다|1|$fix"$'\n'"|4|enter"$'\n'"$go|4|\$echo 아직 출발 안 함"$'\n'"|1|enter"
    film F2 "출발을 묻는 동안 Ctrl+C" "$go|2|ctrl-c"
    film F3 "달리는 중 Ctrl+C" "$go|1|enter"$'\n'"$run|6|ctrl-c"
    film F4 "달리는 중 다른 터미널에서 stop" "$go|1|enter"$'\n'"$run|6|\$'$K/run.sh' stop"
    film F5 "출발을 묻는 동안 q, 겹친 film은 거절" "$go|1|\$script -qec \"'$K/run.sh' film F5b\" /dev/null"$'\n'"|3|q"
    film F6 "띄우는 중 Ctrl+C" "뜨기를 기다린다|2|ctrl-c"
    film F7 "출발 직전(자리 확인이 끝나고 기록을 세는 때) Ctrl+C: 출발하면 안 된다" "$go|1|enter"$'\n'"자리 확인: 맞음|0.2|ctrl-c"
    STUB_WAIT=6 film F8 "로봇의 start.sh가 도는 중 Ctrl+C: 묶음이 남으면 안 된다" "stub start|1|ctrl-c"
    STUB_LATE=15 SETTLE=30 film F9 "로봇의 start.sh가 잠금을 잡기도 전에 Ctrl+C: 늦게 떠도 스스로 내려가야 한다" "stub start|1|ctrl-c"
    end ;;
  deploy)
    rm -rf "$D"; mkdir -p "$D/nav2fleet_ws/src" "$RLV_TMP/home/other"; ln -sfn "$pro" "$RLV_TMP/home/pinky_pro"
    ln -s "$RLV_TMP/home/other" "$D/nav2fleet_ws/src/interfaces"; echo "##### 링크가 있는 폴더(거절해야 한다)"; "$K/run.sh" deploy; echo "rc $?"
    rm -rf "$D"; r deploy ;;
  drive)
    home; r up A; echo "##### 자리 확인 중 Ctrl+C"; TRIG= tty 1; r down; sleep 5
    r up B; echo "##### 출발 뒤 Ctrl+C"; tty 6; r down; sleep 5
    r up C; echo "##### 끝까지 + 겹친 go(거절해야 한다)"; (sleep 9; "$K/run.sh" go; echo "겹친 go rc $?") & p=$!; tty -1; wait $p
    echo "##### 자리가 다를 때 go(거절해야 한다)"; "$K/run.sh" go; echo "rc $?"; r down; sleep 5
    echo "##### 띄우는 중 stop"; (sleep 6; "$K/run.sh" stop; echo "stop rc $?") & p=$!; STUB_WAIT=8 "$K/run.sh" up D; echo "up rc $?"; wait $p; sleep 5
    r up E; echo "##### 달리는 중 다른 터미널에서 stop"; (sleep 13; "$K/run.sh" stop; echo "stop rc $?") & p=$!; tty -1; wait $p; r down
    end ;;
  *) sed -n 2,6p "$0"; exit 2 ;;
esac
