# 사용: repro.sh <out.log> <run_seconds> <late_s or -> [nav2 launch args...]
# late_s가 숫자면 plan_keep을 launch 밖에서 그만큼 늦게 띄운다(plan_keep_node:=false와 함께)
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source ~/gg_build/w6-btorder/install/local_setup.bash
export ROS_DOMAIN_ID=68
out=$1; secs=$2; late=$3; shift 3
M=/mnt/c/Users/pjw/ros2camp/wt/w6-btorder/tools/real_pode/maps
cd ~/gg_build/w6-btorder
: > "$out"
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom --ros-args -r __ns:=/pode1 -r /tf:=tf -r /tf_static:=tf_static >> "$out.tf" 2>&1 &
p1=$!
ros2 run tf2_ros static_transform_publisher --x 0.35 --y 1.55 --frame-id odom --child-frame-id base_footprint --ros-args -r __ns:=/pode1 -r /tf:=tf -r /tf_static:=tf_static -r __node:=st2 >> "$out.tf" 2>&1 &
p2=$!
setsid ros2 launch pode_nav_config nav2.launch.py namespace:=pode1 use_composition:=true \
  map:=$M/arena_v7_a.yaml map_fine:=$M/arena_v7_fine.yaml initial_x:=0.35 initial_y:=1.55 \
  "$@" >> "$out" 2>&1 &
pl=$!
pk=""
if [ "$late" != "-" ]; then
  sleep "$late"
  echo "=== $(date +%T) plan_keep started by hand after ${late}s ===" >> "$out"
  setsid ros2 run pode_plan_keep plan_keep --ros-args -r __ns:=/pode1 >> "$out" 2>&1 &
  pk=$!
  sleep $((secs - late))
else
  sleep "$secs"
fi
echo "=== $(date +%T) state ===" >> "$out"
for n in controller_server planner_server behavior_server bt_navigator; do
  echo "$n: $(timeout 10 ros2 lifecycle get /pode1/$n 2>&1)" >> "$out"
done
echo "is_active: $(timeout 10 ros2 service call /pode1/lifecycle_manager_navigation/is_active std_srvs/srv/Trigger 2>&1 | tail -1)" >> "$out"
[ -n "$pk" ] && kill -INT -$pk 2>/dev/null
kill -INT -$pl 2>/dev/null
sleep 5
kill -9 -$pl 2>/dev/null; [ -n "$pk" ] && kill -9 -$pk 2>/dev/null
kill $p1 $p2 2>/dev/null
pkill -f "gg_build/w6-btorder" 2>/dev/null
pgrep -af "w6-btorder" | head
echo done
