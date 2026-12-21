#!/bin/bash
# WSL 쪽 연결 확인(6단계 첫 일): Isaac Sim이 내보내는 /clock을 받고 /cmd_vel을 보낸다.
# 사용: bash wsl_side.sh <Windows IP(ip route의 default via)> <도메인> <결과 폴더(WSL 경로)> [기다릴 s, 기본 240]
# set -u 를 쓰지 않는다: /opt/ros/jazzy/setup.bash가 정의 안 된 변수를 읽는다
PEER=$1 DOMAIN=$2 OUT=$3 WAIT=${4:-240}
mkdir -p "$OUT"
cat > "$OUT/fastdds_wsl.xml" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com">
  <participant profile_name="peer_$PEER" is_default_profile="true">
    <rtps><builtin><initialPeersList>
      <locator><udpv4><address>$PEER</address></udpv4></locator>
    </initialPeersList></builtin></rtps>
  </participant>
</profiles>
EOF
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export FASTRTPS_DEFAULT_PROFILES_FILE=$OUT/fastdds_wsl.xml FASTDDS_DEFAULT_PROFILES_FILE=$OUT/fastdds_wsl.xml
start=$(date +%s)
# 받는 쪽(Isaac)이 언제 뜨든 만나도록 /cmd_vel을 처음부터 5 Hz로 계속 보낸다
timeout "$WAIT" ros2 topic pub -r 5 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.3}}" > "$OUT/pub.txt" 2>&1 &
PUB=$!
# Isaac 쪽이 뜨기를 기다리며 /clock 한 개를 받는다(최대 WAIT s)
if timeout "$WAIT" ros2 topic echo /clock rosgraph_msgs/msg/Clock --once > "$OUT/clock.txt" 2>&1; then
  echo "clock received after $(( $(date +%s) - start )) s ($(date +%H:%M:%S))"
  ros2 topic info /clock -v > "$OUT/clock_info.txt" 2>&1
  ros2 topic info /cmd_vel -v > "$OUT/cmd_vel_info.txt" 2>&1
  echo "cmd_vel subscribers seen from WSL: $(grep -c 'Node name' "$OUT/cmd_vel_info.txt") endpoints, $(grep -m1 'Subscription count' "$OUT/cmd_vel_info.txt")"
  sleep 60  # Isaac 쪽이 /cmd_vel을 받을 시간
else
  echo "clock NOT received in $WAIT s"; tail -3 "$OUT/clock.txt"
fi
kill $PUB 2>/dev/null; wait $PUB 2>/dev/null
echo "cmd_vel publish lines: $(grep -c publishing "$OUT/pub.txt")"
