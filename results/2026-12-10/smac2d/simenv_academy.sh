# 학원 1207 오후 시뮬 환경: source simenv.sh <domain>
# 실물(도메인 6, 디스커버리 서버 .252:11811)에 붙지 않게 덮어쓴다.
export ROS_DOMAIN_ID=${1:?domain}
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOCALHOST_ONLY=1
export GZ_PARTITION=a1207pm_${ROS_DOMAIN_ID}_$$_$(date +%s)
export GZ_IP=127.0.0.1
case "$ROS_DOMAIN_ID" in 6|81|84) echo "금지 도메인 $ROS_DOMAIN_ID" >&2; return 1 2>/dev/null || exit 1;; esac
