#!/usr/bin/env bash
# run.sh의 모든 단계를 로봇 없이 해 본다. 도메인 76, localhost 안에서만 돈다. 먼저 build_pc.sh를 한 번 돌린다
#   rehearse.sh deploy   가짜 홈에 배포 · 빌드(처음 1분 30초쯤). 깊은 곳 링크를 거절하는지도 본다
#   rehearse.sh drive    띄우기 → 출발 → 정지를 다섯 경우로(5분쯤)
source "$(dirname "$(readlink -f "$0")")/env.sh"; K=$RH/../scripts
export PATH=$RH/bin:$PATH RLV_DATA=$RLV_TMP/data RLV_SERVER=off RLV_DOMAIN=76
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_DOMAIN_ID
D=$RLV_TMP/home/ifp_rl1224 H=$RLV_TMP/home/ifp_rl1224/nav2fleet_real
r() { echo "##### $*"; "$K/run.sh" "$@"; echo "rc $?"; }
tty() { python3 "$RH/ptyrun.py" "$1" "$K/run.sh" go; }   # 가짜 터미널에서 go. $1초 뒤 Ctrl+C
case ${1:-} in
  deploy)
    rm -rf "$D"; mkdir -p "$D/nav2fleet_ws/src" "$RLV_TMP/home/other"; ln -sfn ~/pinky_pro "$RLV_TMP/home/pinky_pro"
    ln -s "$RLV_TMP/home/other" "$D/nav2fleet_ws/src/interfaces"; echo "##### 링크가 있는 폴더(거절해야 한다)"; "$K/run.sh" deploy; echo "rc $?"
    rm -rf "$D"; r deploy ;;
  drive)
    export RLV_NS=pode1; rm -rf "$RLV_TMP/data/robot" "$H/bags" "$H/logs"; cp "$RH/stub_start.sh" "$H/start.sh"; chmod +x "$H/start.sh"
    l="export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"; grep -qx "$l" "$H/net.sh" || echo "$l" >> "$H/net.sh"   # 녹화기도 PC 안에서만
    [ "$(command -v ssh)" = "$RH/bin/ssh" ] || { echo "가짜 ssh가 아니다"; exit 2; }
    "$RH/local_only.sh" & w=$!; trap 'kill $w 2> /dev/null' EXIT
    r up A; echo "##### 자리 확인 중 Ctrl+C"; TRIG= tty 1; r down; sleep 5
    r up B; echo "##### 출발 뒤 Ctrl+C"; tty 6; r down; sleep 5
    r up C; echo "##### 끝까지 + 겹친 go(거절해야 한다)"; (sleep 9; "$K/run.sh" go; echo "겹친 go rc $?") & p=$!; tty -1; wait $p
    echo "##### 자리가 다를 때 go(거절해야 한다)"; "$K/run.sh" go; echo "rc $?"; r down; sleep 5
    echo "##### 띄우는 중 stop"; (sleep 6; "$K/run.sh" stop; echo "stop rc $?") & p=$!; STUB_WAIT=8 "$K/run.sh" up D; echo "up rc $?"; wait $p; sleep 5
    r up E; echo "##### 달리는 중 다른 터미널에서 stop"; (sleep 13; "$K/run.sh" stop; echo "stop rc $?") & p=$!; tty -1; wait $p; r down
    kill $w; wait $w 2> /dev/null; trap - EXIT; echo "##### 통신 범위"; cat "$RLV_TMP/data/local_only.txt" ;;
  *) sed -n 2,4p "$0"; exit 2 ;;
esac
