# 7단계(MPPI 다시 판 + 청소 고침 ②) 공용 환경: 5단계와 같은 키트 · PC 빌드 · 프로필. TAG와 NAV_CTL은 명령행에서 준다
cd ~/ros2camp/wt/c-1214-pc || return 1
export NAV2FLEET_WS_SETUP=$HOME/ros2camp/wt/c-1214/install/setup.bash
SUPER=1 source tools/real_pode/pc_env.sh || return 1
export HOSTS="pode2=pinky@192.168.0.201 pode1=pinky@192.168.0.200 pode3=pinky@192.168.0.202" CLEANER=pode2
# SWAP_P23=1: 판 1 끝 자리(pode3 P-2, pode1 P-3) 그대로 시작한다(robots.sh는 HOSTS 순서대로 P-2 · P-3을 준다)
[ "${SWAP_P23:-}" = 1 ] && export HOSTS="pode2=pinky@192.168.0.201 pode3=pinky@192.168.0.202 pode1=pinky@192.168.0.200"
export PROFILE=$PWD/tools/real_pode/transport_cleaner/demo_1214.conf
K=$PWD/tools/real_pode/transport_cleaner
# 청소 로봇은 NAV_CTL을 받지 않는다(RPP)
[ -z "${CLEANER_NAV:-}" ] || { echo "멈춤: CLEANER_NAV가 있다"; return 1; }
case "${TAG:-}:${NAV_CTL:-}" in
  1214_s7_a3g*:a3g|1214_s7_rpp*:rpp) export NAV_CTL ;;
  *) echo "멈춤: TAG와 NAV_CTL을 짝으로 준다(TAG=1214_s7_a3g NAV_CTL=a3g 또는 TAG=1214_s7_rpp NAV_CTL=rpp)"; return 1 ;;
esac
