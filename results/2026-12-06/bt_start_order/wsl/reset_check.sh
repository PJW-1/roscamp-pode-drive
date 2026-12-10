# 실패한 bringup 뒤 RESET + STARTUP이 실제 Nav2에서 bt_navigator를 켜는지 본다(StartAfterServer의 재시도와 같은 순서)
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source ~/gg_build/w6-btorder/install/local_setup.bash
export ROS_DOMAIN_ID=68
out=$1
M=/mnt/c/Users/pjw/ros2camp/wt/w6-btorder/tools/real_pode/maps
cd ~/gg_build/w6-btorder
: > "$out"
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom --ros-args -r __ns:=/pode1 -r /tf:=tf -r /tf_static:=tf_static > /dev/null 2>&1 &
p1=$!
ros2 run tf2_ros static_transform_publisher --x 0.35 --y 1.55 --frame-id odom --child-frame-id base_footprint --ros-args -r __ns:=/pode1 -r /tf:=tf -r /tf_static:=tf_static -r __node:=st2 > /dev/null 2>&1 &
p2=$!
setsid ros2 launch pode_nav_config nav2.launch.py namespace:=pode1 use_composition:=true \
  map:=$M/arena_v7_a.yaml map_fine:=$M/arena_v7_fine.yaml initial_x:=0.35 initial_y:=1.55 \
  bt_after_plan_keep:=false plan_keep_delay_s:=15 >> "$out" 2>&1 &
pl=$!
sleep 30
S=/pode1/lifecycle_manager_navigation/manage_nodes
echo "=== $(date +%T) RESET ===" >> "$out"
timeout 60 ros2 service call $S nav2_msgs/srv/ManageLifecycleNodes "{command: 3}" 2>&1 | tail -1 >> "$out"
echo "=== $(date +%T) STARTUP ===" >> "$out"
timeout 120 ros2 service call $S nav2_msgs/srv/ManageLifecycleNodes "{command: 0}" 2>&1 | tail -1 >> "$out"
for n in controller_server planner_server behavior_server bt_navigator; do
  echo "$n: $(timeout 15 ros2 lifecycle get /pode1/$n 2>&1)" >> "$out"
done
kill -INT -$pl 2>/dev/null; sleep 5; kill -9 -$pl 2>/dev/null; kill $p1 $p2 2>/dev/null
pkill -f "gg_build/w6-btorder" 2>/dev/null
echo done
