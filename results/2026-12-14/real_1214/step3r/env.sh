# 3단계 공용 환경: 키트는 PC용 브랜치 fix/kit-two-robots-1214, PC 빌드는 C worktree, 시연 프로필
cd ~/ros2camp/wt/c-1214-pc || exit 1
export NAV2FLEET_WS_SETUP=$HOME/ros2camp/wt/c-1214/install/setup.bash
SUPER=1 source tools/real_pode/pc_env.sh || exit 1
export HOSTS="pode2=pinky@192.168.0.201 pode1=pinky@192.168.0.200 pode3=pinky@192.168.0.202" CLEANER=pode2
export PROFILE=$PWD/tools/real_pode/transport_cleaner/demo_1214.conf
K=$PWD/tools/real_pode/transport_cleaner
TAG=${TAG:-1214_s3r}
