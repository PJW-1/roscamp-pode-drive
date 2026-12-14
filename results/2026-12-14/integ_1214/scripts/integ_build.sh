# 통합 overlay: 사용 bash integ_build.sh <tar> <commit> <패키지...>. release 빌드(4dd5aec36) 위에 바뀐 패키지만 빌드
TAR=$1; HEAD=$2; shift 2
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source $HOME/gg_build/r1214/release/src/install/setup.bash
O=${O:-$HOME/gg_build/r1214/integ}
[ -d $O ] && mv $O $O.old.$(date +%H%M%S)
mkdir -p $O/src && tar -xf "$TAR" -C $O/src || exit 1
# 빌드가 실패하면 .built_head를 쓰지 않고 멈춘다(12-14 Codex: tail 파이프가 실패를 가렸다. 판에 쓴 사본에는 이 검사가 없었다)
cd $O/src && colcon build --packages-select "$@" > $O/build.log 2>&1; rc=$?
tail -6 $O/build.log
[ $rc = 0 ] || { echo "colcon build failed rc=$rc, see $O/build.log"; exit 1; }
echo "$HEAD" > $O/src/install/.built_head
source $O/src/install/local_setup.bash
python3 -c "import fleet_core; print(fleet_core.__file__)"
grep -n "OUT_DOCK:\|O_X:" $(python3 -c "import fleet_core,os;print(os.path.dirname(fleet_core.__file__))")/data/fleet_map_v7.yaml
ros2 pkg prefix fleet_gz_sim; ros2 pkg prefix pode_nav_config; ros2 pkg prefix pode_fsm
