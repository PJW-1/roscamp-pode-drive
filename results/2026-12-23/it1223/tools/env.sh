# source 전용. 팀 dev 1차 통합 시험(12-18) 공통 값. 팀 키트 파일은 고치지 않는다
export IT=$HOME/ros2camp/it_1218
export IT_REPO=$HOME/ros2camp/wt/team-it-1218 IPONIC_REPO=$HOME/ros2camp/wt/team-it-1218
export KIT=$IT_REPO/tools/real_pode/transport_cleaner
export IT_PC=192.168.2.252
# PC는 pc_env.sh, 로봇은 bin/ssh가 이 값을 넘겨 net.sh가 읽는다
# 포트 11812 = 우리 로봇만 쓰는 서버(팀원 노드의 닿지 않는 주소가 11811 서버를 막은 12-18 일 때문). 통합 시험은 IT_PORT=11811
# IT_DS=<주소>면 다른 PC의 서버를 쓴다(12-23 팀원 PC 192.168.2.19)
export DISCOVERY_SERVER=${IT_DS:-$IT_PC}:${IT_PORT:-11812}
export NAV2FLEET_WS_SETUP=$HOME/ros2camp/build_it1218/install/setup.bash
export CONF=$IT/hosts.conf PROFILE=$KIT/demo_1214.conf FAKE_ARMS=none
# 로봇에서 홈 대신 쓸 폴더(주소=폴더). 홈의 ~/nav2fleet_*는 팀원 것(pode1 · pode3)과 우리 실물 판 것(pode2)이라 따로 둔다
export IT_DIRS="192.168.2.200=ifp_it1218 192.168.2.201=ifp_it1218 192.168.2.11=ifp_it1218"
case :$PATH: in *:$IT/bin:*) ;; *) export PATH=$IT/bin:$PATH ;; esac
# 배포의 rsync도 반드시 bin/ssh를 지나게 한다(셸에 남은 RSYNC_RSH가 팀원 폴더로 보내지 않게)
export RSYNC_RSH=$IT/bin/ssh
# 팀 키트와 같은 통신 설정. IT_LOCAL=<도메인>이면 이 PC 안에서만(로봇 · 서버 안 씀)
it_net() {
  source "$IT_REPO/tools/real_pode/pc_env.sh" || return 1
  [ -n "${IT_LOCAL:-}" ] || return 0
  [ "$IT_LOCAL" != 6 ] || { echo "IT_LOCAL은 6이 아닌 번호"; return 1; }
  unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
  export ROS_DOMAIN_ID=$IT_LOCAL ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
}
