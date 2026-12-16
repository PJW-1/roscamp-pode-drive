#!/usr/bin/env bash
# pode2를 경기장에서 뺐다가 P-1에 다시 놓은 뒤: 위치 추정을 P-1(0.12, 0.10, 90°)로 다시 맞추고 추정 위치를 본다
source ~/ros2camp/wt/c-1214-pc/tools/real_pode/pc_env.sh || exit 1
echo "== $(date +%T) domain $ROS_DOMAIN_ID /pode2/initialpose ← P-1"
timeout 20 ros2 topic pub --once -w 1 /pode2/initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
 "{header: {frame_id: map}, pose: {pose: {position: {x: 0.12, y: 0.10}, orientation: {z: 0.7071068, w: 0.7071068}}, covariance: [0.0025,0,0,0,0,0, 0,0.0025,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.0076]}}" || { echo "멈춤: initialpose를 못 보냄"; exit 1; }
sleep 3
timeout 15 ros2 topic echo --once /pode2/amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped 2>&1 | python3 -c "
import sys, math, yaml
d = yaml.safe_load(sys.stdin.read().split('---')[0]); p = d['pose']['pose']; q = p['orientation']
yaw = math.degrees(math.atan2(2*(q['w']*q['z']+q['x']*q['y']), 1-2*(q['y']**2+q['z']**2)))
c = d['pose']['covariance']
print(f\"amcl x {p['position']['x']:.3f} y {p['position']['y']:.3f} yaw {yaw:.1f}° | sd x {c[0]**.5*100:.1f} y {c[7]**.5*100:.1f} cm\")
" || echo "amcl_pose를 못 읽음"
