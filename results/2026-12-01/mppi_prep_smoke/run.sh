#!/bin/bash
# Smoke run of the real Nav2 launch on the PC.  run.sh mppi|ctrl
# mppi: mppi_timed:=true, send one goal, record compute_ms. ctrl: no mppi_timed, params/tree only.
MODE=${1:?mppi or ctrl}
SRC=/mnt/c/Users/pjw/ros2camp/pd-mppi-prep
KIT=$SRC/tools/real_pode
MAPS=$KIT/maps
OUT=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/n26/smoke/$MODE
B=$HOME/gg_build/mppi_prep
rm -rf "$OUT"; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=44 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
export RCUTILS_COLORIZED_OUTPUT=0
NS=pode1
# Start pose in the open HALL lane, facing +x, so the path to the goal starts straight
# (RotationShim angular_dist_threshold 0.25 rad would otherwise rotate forever with fixed TF)
X0=0.5; Y0=0.57; YAW0=0.0
GX=1.5; GY=0.57

echo "== make_params (speed 0.12)" | tee "$OUT/run.txt"
python3 "$KIT/make_params.py" --speed 0.12 --out "$B/params_$MODE" 2>&1 | tee -a "$OUT/run.txt"
[ "$MODE" = mppi ] && MPPI_ARG=mppi_timed:=true || MPPI_ARG=mppi_timed:=false

LAUNCH_ARGS=(namespace:=$NS use_sim_time:=false map:=$MAPS/arena_v7_a.yaml
  map_fine:=$MAPS/arena_v7_fine.yaml keepout_mask:=$MAPS/arena_v7_keepout.yaml
  params_file:=$B/params_$MODE/nav2_params.yaml avoidance_params_file:=$B/params_$MODE/avoidance.yaml
  initial_x:=$X0 initial_y:=$Y0 initial_yaw:=$YAW0 peer_obstacles:=false
  log_level:=warn use_composition:=true plan_keep:=true follow_wall:=false $MPPI_ARG)
echo "== ros2 launch pode_nav_config nav2.launch.py ${LAUNCH_ARGS[*]}" | tee -a "$OUT/run.txt"

PIDS=()
# fixed TF: map->odom identity, odom->base_footprint at the start pose (no robot, no AMCL scan)
setsid ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom \
  --ros-args -r /tf:=/$NS/tf -r /tf_static:=/$NS/tf_static > "$OUT/tf1.log" 2>&1 &
PIDS+=($!)
setsid ros2 run tf2_ros static_transform_publisher --x $X0 --y $Y0 --yaw $YAW0 \
  --frame-id odom --child-frame-id base_footprint \
  --ros-args -r /tf:=/$NS/tf -r /tf_static:=/$NS/tf_static > "$OUT/tf2.log" 2>&1 &
PIDS+=($!)
setsid ros2 topic pub -r 20 /$NS/odom nav_msgs/msg/Odometry \
  "{header: {frame_id: odom}, child_frame_id: base_footprint, pose: {pose: {position: {x: $X0, y: $Y0}, orientation: {w: 1.0}}}}" \
  > "$OUT/odom.log" 2>&1 &
PIDS+=($!)

setsid ros2 launch pode_nav_config nav2.launch.py "${LAUNCH_ARGS[@]}" > "$OUT/launch.log" 2>&1 &
LPID=$!
echo "launch pid $LPID, helpers ${PIDS[*]}" >> "$OUT/run.txt"

NODES="map_server map_server_fine amcl controller_server planner_server behavior_server bt_navigator keepout_mask_server costmap_filter_info_server"
ok=0
for i in $(seq 90); do
  sleep 2
  all=1
  for n in $NODES; do
    s=$(timeout 5 ros2 lifecycle get /$NS/$n 2>/dev/null | awk '{print $1}')
    [ "$s" = active ] || { all=0; break; }
  done
  [ $all = 1 ] && { ok=1; break; }
done
echo "== lifecycle (all active: $ok after ~$((i*2)) s)" | tee -a "$OUT/run.txt"
for n in $NODES; do echo "$n: $(timeout 5 ros2 lifecycle get /$NS/$n 2>&1)"; done | tee -a "$OUT/run.txt"
echo "== node list" >> "$OUT/run.txt"; timeout 10 ros2 node list >> "$OUT/run.txt" 2>&1

echo "== controller_plugins" | tee -a "$OUT/run.txt"
timeout 10 ros2 param get /$NS/controller_server controller_plugins 2>&1 | tee -a "$OUT/run.txt"
echo "== FollowPathMPPI params (dump)" >> "$OUT/run.txt"
timeout 20 ros2 param dump /$NS/controller_server > "$OUT/controller_server_params.yaml" 2>&1
for p in plugin primary_controller timed_controller batch_size time_steps model_dt vx_max \
         summary_period_s slow_ms summary_level angular_dist_threshold; do
  echo "FollowPathMPPI.$p: $(timeout 10 ros2 param get /$NS/controller_server FollowPathMPPI.$p 2>&1)"
done | tee -a "$OUT/run.txt"
echo "== bt xml" | tee -a "$OUT/run.txt"
BT=$(timeout 10 ros2 param get /$NS/bt_navigator default_nav_to_pose_bt_xml 2>&1)
echo "$BT" | tee -a "$OUT/run.txt"
BTF=$(echo "$BT" | sed -n 's/^String value is: //p')
grep -n default_controller "$BTF" 2>&1 | tee -a "$OUT/run.txt"
[ -f "$BTF" ] && cp "$BTF" "$OUT/bt_tree.xml"

if [ "$MODE" = mppi ] && [ $ok = 1 ]; then
  sleep 3
  setsid ros2 bag record -s mcap -o "$OUT/bag_compute_ms" /$NS/FollowPathMPPI/compute_ms \
    > "$OUT/bag.log" 2>&1 &
  BAGPID=$!
  sleep 3
  echo "== goal ($GX, $GY) from ($X0, $Y0)" | tee -a "$OUT/run.txt"
  setsid timeout -s INT 45 ros2 action send_goal /$NS/navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $GX, y: $GY}, orientation: {w: 1.0}}}}" \
    > "$OUT/goal.log" 2>&1 &
  GPID=$!
  sleep 4
  timeout -s INT 15 ros2 topic hz /$NS/FollowPathMPPI/compute_ms > "$OUT/hz.txt" 2>&1
  timeout -s INT 20 ros2 topic echo /$NS/FollowPathMPPI/compute_ms --field data > "$OUT/echo.txt" 2>&1
  wait $GPID
  echo "goal exit $?" >> "$OUT/run.txt"
  sleep 12   # let one more summary window pass
  kill -INT $BAGPID; wait $BAGPID
fi

echo "== stopping launch (SIGINT)" | tee -a "$OUT/run.txt"
kill -INT -- -$LPID 2>/dev/null || kill -INT $LPID
for i in $(seq 30); do kill -0 $LPID 2>/dev/null || break; sleep 1; done
kill -0 $LPID 2>/dev/null && { echo "launch still alive after 30 s, TERM" | tee -a "$OUT/run.txt"; kill -TERM -- -$LPID; sleep 5; }
for p in "${PIDS[@]}"; do kill -INT -- -$p 2>/dev/null || kill -INT $p 2>/dev/null; done
sleep 3
for p in "${PIDS[@]}"; do kill -KILL -- -$p 2>/dev/null; done
kill -KILL -- -$LPID 2>/dev/null
ls /tmp/nav2_tree_mppi_* /tmp/nav2_overlay_* 2>/dev/null | tail -5 >> "$OUT/run.txt"
echo "== leftovers" >> "$OUT/run.txt"
ps -eo pid,cmd | grep -E "ros2|component_container|nav2|launch|static_transform|plan_keep" | grep -v grep >> "$OUT/run.txt"
echo done >> "$OUT/run.txt"
