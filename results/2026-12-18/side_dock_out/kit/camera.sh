#!/usr/bin/env bash
# 도킹용 카메라: camera.sh tx podeN(로봇 송출, 앞에서 돎) | rx podeN(PC 받기, 앞에서 돎) | off podeN(송출 남은 것 끄기)
source "$(dirname "$(readlink -f "$0")")/env.sh"
case ${2:-} in pode1) port=4000 ;; pode2) port=4001 ;; pode3) port=4002 ;; *) sed -n 2p "$0"; exit 2 ;; esac
h=$(source "$CONF"; for p in $HOSTS; do [ "${p%%=*}" = "$2" ] && echo "${p#*=}"; done)
case $1 in
  # Ctrl+C로 ssh만 끊기면 로봇의 송출이 남으므로 끝날 때 끈다
  tx) me=$(readlink -f "$0") pod=$2; trap '"$me" off "$pod"' EXIT; trap 'exit 130' INT TERM HUP
    /usr/bin/ssh -o BatchMode=yes "$h" "bash -s -- $IT_PC $port" < "$IT_REPO/pode/pode_vision/scripts/camera_tx.sh" ;;
  # 영상 한 장이 기본 공유메모리보다 커서 PC 안에서 버려지므로 늘린다
  rx) it_net && export FASTRTPS_DEFAULT_PROFILES_FILE=$IT/camera_shm.xml FASTDDS_DEFAULT_PROFILES_FILE=$IT/camera_shm.xml && exec ros2 launch pode_vision vision.launch.py robot:="$2" ;;
  # 이 시험이 보낸 것만 끈다(주소와 포트가 모두 같은 송출)
  off) exec /usr/bin/ssh -o BatchMode=yes "$h" "pkill -TERM -f '[g]st-launch-1.0 .*host=$IT_PC port=$port '; [ \$? -le 1 ]" ;;
  *) sed -n 2p "$0"; exit 2 ;;
esac
