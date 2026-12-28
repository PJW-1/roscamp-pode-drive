#!/usr/bin/env bash
# 12-28 실물 두 주행의 상자 자리를 Gazebo에서 5판씩 돌린다: run.sh <새 결과 폴더> rl|mppi|rl_block|mppi_block
#   녹화 · 판 돌리기 · 판정은 results/2026-12-24/rl_video/gz의 것을 그대로 부른다. 환경 값: BUILD(작업공간), BENCH_REPEATS(기본 5)
#   파란 통로 선은 뺀다(BUILD에 설치된 월드의 모양뿐인 path_ 줄을 지운다)
HERE=$(dirname "$(readlink -f "$0")"); REPO=$(git -C "$HERE" rev-parse --show-toplevel); G=$REPO/results/2026-12-24/rl_video/gz
O=${1:+$(realpath -m "$1")} S=${2:-}; B=${BUILD:-$HOME/ros2camp/build_repro1228} N=${BENCH_REPEATS:-5}
case $S in  # 실물과 같은 설정(PLAN_KEEP=0은 둘 다)
  rl|rl_block) CTL=FollowPathRL; args=(aisle_first:=true nav_overrides:="$REPO/sim/fleet_gz_sim/nav_overrides/follow_path_rl_demohistsym.yaml") ;;
  mppi|mppi_block) CTL=FollowPathMPPI_G_settle_A3_e_f_g; args=(aisle_first:=false goal_controller:=$CTL) ;;
  *) O= ;;
esac
[ -n "$O" ] && [ ! -e "$O" ] || { echo "usage: run.sh NEW_DIR rl|mppi|rl_block|mppi_block"; exit 2; }
if pgrep -f "gz sim" > /dev/null; then echo "다른 Gazebo가 돈다"; exit 3; fi
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
source /opt/ros/jazzy/setup.bash; source "$B/install/setup.bash" || exit 1
export ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp GZ_PARTITION=repro1228_$$
sed -i '/<visual name="path_.*<\/visual>$/d' "$B/install/fleet_gz_sim/share/fleet_gz_sim/worlds/arena_v7.sdf"
mkdir -p "$O/legs"; cd "$O" || exit 1
echo "$S start $(date -Is) commit $(git -C "$REPO" rev-parse --short HEAD)$(git -C "$REPO" diff --quiet HEAD || echo +)" | tee runs.txt
setsid ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false fsm:=false start:=O_IN lidar_noise:=0.003 nav_log_level:=info scan_filter:=false \
  plan_keep:=false "${args[@]}" > launch.log 2>&1 & up=$!
film= bag=
down() { for p in $film $bag; do kill -TERM "$p" 2> /dev/null; wait "$p" 2> /dev/null; done; kill -INT -- "-$up" 2> /dev/null
  for _ in $(seq 20); do pgrep -g "$up" > /dev/null || break; sleep 1; done; kill -KILL -- "-$up" 2> /dev/null; }
trap down EXIT; trap 'exit 130' INT TERM
ok=0; for _ in $(seq 60); do kill -0 $up 2> /dev/null || break; timeout 10 ros2 lifecycle get /pode1/bt_navigator 2> /dev/null | grep -q '^active' && { ok=1; break; }; sleep 2; done
[ $ok = 1 ] || { echo "Nav2가 뜨지 않았다" | tee -a runs.txt; exit 4; }
sleep 5; python3 "$G/film.py" "$O/film.mp4" > film.log 2>&1 & film=$!
ros2 bag record --use-sim-time -s mcap -o bag /pode1/{scan,odom,tf,cmd_vel,amcl_pose,plan,sim/truth} > bag.log 2>&1 & bag=$!
sleep 4; nvidia-smi pmon -c 1 -s m > gpu.txt 2>&1
python3 "$G/bench_scene.py" --config "$HERE/scene.yaml" --scenario "$S" --controllers $CTL --out "$O/legs" --repeats "$N" > bench.out 2>&1; rc=$?
echo "bench rc $rc, $(tail -1 bench.out)" | tee -a runs.txt
trap - EXIT; down; tail -1 film.log; python3 "$G/clips.py" "$O"
python3 "$G/judge.py" "$O" "$N" "$HERE/scene.yaml" > table.md; rc=$?; cat table.md; echo "$S end $(date -Is) judge rc $rc" | tee -a runs.txt; exit $rc
