# 도킹 판(6): PC는 test/dock-real-2026-12-14 빌드본(키트 포함), 로봇은 C 그대로 + DOCK_STUB=1
cd ~/ros2camp/wt/team-dock-test-1214 || return 1
export NAV2FLEET_WS_SETUP=$HOME/gg_build/dock-test-1214/install/setup.bash
export IPONIC_REPO=$PWD
source tools/real_pode/pc_env.sh || return 1
export HOSTS="pode1=pinky@192.168.0.200 pode2=pinky@192.168.0.201 pode3=pinky@192.168.0.202" CLEANER=pode2
export PROFILE=$PWD/tools/real_pode/transport_cleaner/demo_1214.conf
K=$PWD/tools/real_pode/transport_cleaner
S6=~/real_1214/step6
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/real_1214/step6/shm16.xml
