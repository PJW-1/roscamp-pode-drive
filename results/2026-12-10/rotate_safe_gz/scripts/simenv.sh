# shellcheck shell=bash
# 집 PC(WSL2) 판 환경: source simenv.sh <도메인>. 학원 PC simenv.sh와 같은 몫(도메인, localhost 탐색, 고유 GZ_PARTITION)에
# 집 PC 렌더링(GALLIUM_DRIVER=d3d12, 12-08 gz1.sh와 같음)을 더했다. ROS · 의존 꾸러미는 부르는 쪽이 w6_env.sh로 먼저 읽는다.
[ -n "${1:-}" ] || { echo "usage: source simenv.sh <domain>"; return 2; }
export ROS_DOMAIN_ID=$1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GALLIUM_DRIVER=d3d12
export GZ_PARTITION=rs1210_d${1}_$$
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
