#!/usr/bin/env bash
# 6단계 PC bag: 도킹 액션 피드백 · 상태, camera_info, 로봇 상태. 영상 원본은 뺀다
source ~/real_1214/step6/env6.sh || exit 1
# 디스커버리 서버에서 전체 그래프를 봐야 토픽을 찾는다(12-14 첫 판은 이것이 없어 0개 기록)
export ROS_SUPER_CLIENT=TRUE
TAG=${TAG:?}
t=()
for r in pode1 pode2 pode3; do
  t+=(/$r/dock/_action/feedback /$r/dock/_action/status /$r/camera/camera_info /$r/state /$r/move_plan)
done
exec ros2 bag record --include-hidden-topics -o $S6/bag_pc_$TAG "${t[@]}"
