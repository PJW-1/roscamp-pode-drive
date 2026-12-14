# 4단계 공용 변수(cleaner_1214b.md 0.1절, release 트리 대신 오늘 PC 트리 c-1214-pc)
REL=~/ros2camp/wt/c-1214-pc
K=$REL/tools/real_pode; TC=$K/transport_cleaner
CL=pode2; CL_H=pinky@192.168.0.201
OUT=~/iponic_runs/transport_cleaner; mkdir -p $OUT
export NAV2FLEET_WS_SETUP=$HOME/ros2camp/wt/c-1214/install/setup.bash
TAG=${TAG:-1214_s4_ca2}
