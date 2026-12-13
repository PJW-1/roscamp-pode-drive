# 통합 overlay: 사용 bash integ_build.sh <tar> <commit> <패키지...>. release 빌드(4dd5aec36) 위에 바뀐 패키지만 빌드
TAR=$1; HEAD=$2; shift 2
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source $HOME/gg_build/r1214/release/src/install/setup.bash
O=${O:-$HOME/gg_build/r1214/integ}
[ -d $O ] && mv $O $O.old.$(date +%H%M%S)
mkdir -p $O/src && tar -xf "$TAR" -C $O/src || exit 1
cd $O/src && colcon build --packages-select "$@" 2>&1 | tail -6
echo "$HEAD" > $O/src/install/.built_head
source $O/src/install/local_setup.bash
python3 -c "import fleet_core; print(fleet_core.__file__)"
grep -n "OUT_DOCK:\|O_X:" $(python3 -c "import fleet_core,os;print(os.path.dirname(fleet_core.__file__))")/data/fleet_map_v7.yaml
ros2 pkg prefix fleet_gz_sim; ros2 pkg prefix pode_nav_config; ros2 pkg prefix pode_fsm
