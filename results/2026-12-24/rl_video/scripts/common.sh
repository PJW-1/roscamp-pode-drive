# RL 영상 촬영 공통 값(source 전용). 12-02 실물의 scripts/common.sh를 바탕으로 했다
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
BASE=${RLV_DATA:-$(dirname "$HERE")}
REPO=$(git -C "$HERE" rev-parse --show-toplevel)
KIT=$REPO/tools/real_pode
NS=${RLV_NS:-pode2}
R=pinky@192.168.2.201
DIR=ifp_rl1224                    # 로봇의 새 폴더. 통합 시험 폴더(ifp_it1224 등)는 건드리지 않는다
POLICY=store_arena_demohistsym
START="0.25 0.575 0"              # x y yaw(0도)
GOAL="1.645 0.55 0"               # x y yaw(0도)
BOXES="0.855,0.404,0.945,0.544 1.355,0.614,1.445,0.754"   # 상자 1, 상자 2(왼쪽 x, 아래 y, 오른쪽 x, 위 y)
# 11-27 Gazebo에서 이 장면을 통과한 설정(통로 먼저 켬, 길 유지 끔). 시작 자리 확인은 where.py로 한다:
# pode_fsm의 확인(LOC_TRUST)은 안 맞으면 AMCL을 주차 자리로 옮기는데 이 출발점은 주차 자리가 아니다
START_ENV="RL_POLICY=$POLICY AISLE_FIRST=1 PLAN_KEEP=0 LOC_TRUST=0"
# 배포한 코드가 바뀌었는지 보는 폴더
CODE=(interfaces/fleet_interfaces pode tools/real_pode sim/fleet_gz_sim/nav_overrides/follow_path_rl.yaml)
# 로봇에서 빌드할 것(이 판에 쓰는 것만)
PKGS="fleet_interfaces pode_fsm pode_nav_config pode_avoidance pode_peer_obstacles pode_scan_filter pode_dock pode_plan_keep pode_aisle_first pode_rpp_center"
# 팀 통합 시험(서버 11811, 도메인 6)과 섞이지 않게 서버와 도메인을 따로 쓴다
export DISCOVERY_SERVER=${RLV_SERVER:-192.168.2.252:11812} NET_DOMAIN=${RLV_DOMAIN:-16}   # RLV_*는 PC 안 시험용
NETENV="DISCOVERY_SERVER=$DISCOVERY_SERVER NET_DOMAIN=$NET_DOMAIN"
out=$BASE/robot/$NS runs=$BASE/runs
SSH=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=2 -o ServerAliveCountMax=3)
MUX=/tmp/rl_video_ssh             # 정지 명령이 접속을 기다리지 않게 열어 두는 연결
say() { mkdir -p "$runs"; echo "$(date +%T) $*" | tee -a "$runs/run_${TAG:-setup}.log"; }
raw() { ssh "${SSH[@]}" "$R" "$1"; }                                                   # 로봇 원래 홈(읽기)
on() { ssh "${SSH[@]}" "$R" "export HOME=\"\$HOME/$DIR\" $NETENV; cd ~/nav2fleet_real || exit 1; $1"; }   # 새 폴더를 홈으로
WS=${RLV_BUILD:-$HOME/ros2camp/build_rlvideo1224}/install/setup.bash     # PC에서 state 메시지를 읽는 데만 쓴다
pcenv() { [ -f "$WS" ] || { echo "PC 작업공간이 없다: $WS"; return 1; }; NAV2FLEET_WS_SETUP=$WS SUPER=1 source "$KIT/pc_env.sh" || return 1
  [ "$DISCOVERY_SERVER" != off ] || export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; }   # off는 PC 안 시험용
# 로봇에서 도는 ROS · 녹화 · 빌드(다른 폴더 · 다른 사람 것 포함)
BUSY='ps -eo lstart,args | grep -E "[-]-ros-args|[r]os2 launch|[r]os2 bag|[c]olcon build|[c]pu_log" | cut -c12-150'
