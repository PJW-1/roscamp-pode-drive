# 8단계 통합 판: PC는 팀 test/dock-real-2026-12-14 빌드본(키트 · 도킹 노드 · camera_rx) + fleet_core 덧씌움(개인 test/integrated-1214), 로봇은 C 그대로 + DOCK_STUB=1
cd ~/ros2camp/wt/team-dock-test-1214 || return 1
export NAV2FLEET_WS_SETUP=$HOME/gg_build/dock-test-1214/install/setup.bash
export IPONIC_REPO=$PWD
source tools/real_pode/pc_env.sh || return 1
export HOSTS="pode1=pinky@192.168.0.200 pode2=pinky@192.168.0.201 pode3=pinky@192.168.0.202" CLEANER=pode2
export PROFILE=$PWD/tools/real_pode/transport_cleaner/demo_1214.conf
# 판 스위치(사용자 12-14 19:4x): MPPI A3g, 로봇 costmap bag 끔, 세 대 도킹 노드, 청소 로봇 집 칸 마커 도킹, 청소 두 바퀴(둘째 바퀴가 주차 뒤에 돈다)
export NAV_CTL=a3g BAG_COSTMAP=0 DOCK_FRONT=true DOCK_MODE=node ALLOW_DOCK_NODE=1 CLEAN_DOCK=true CLEAN_MAX_LAPS=2
K=$PWD/tools/real_pode/transport_cleaner
S8=~/real_1214/step8
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/real_1214/step6/shm16.xml
