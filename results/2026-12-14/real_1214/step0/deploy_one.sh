#!/usr/bin/env bash
# 0단계: 로봇 한 대에 C(8e95427a) 배포 → 빌드 1)(TB 뺌) → SOURCE_COMMIT → kit_check, 그 뒤 따로 빌드 2)(TB)
# 쓰는 법: deploy_one.sh pinky@<주소>
set -uo pipefail
H=$1
SRC=~/ros2camp/wt/c-1214
SHA=8e95427a
source ~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh > /dev/null
echo "== $(date +%T) $H 시작"
{ pode_down $H \
  && [ "$(git -C $SRC rev-parse --short=8 HEAD)" = $SHA ] \
  && [ -z "$(git -C $SRC status --porcelain)" ] \
  && $SRC/tools/real_pode/deploy.sh $H \
  && echo "== $(date +%T) 빌드 1) 시작" \
  && ssh $H 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build --parallel-workers 2 --packages-skip pode_turn_band 2>&1 | tail -15; exit ${PIPESTATUS[0]}' \
  && ssh $H "echo $SHA > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && $RB/tools/real_pode/kit_check.sh $H $SRC; } || { echo "== $(date +%T) 멈춤: 배포 · 빌드 1) · 확인 중 한 단계 실패"; exit 1; }
echo "== $(date +%T) 빌드 2) TB 시작"
ssh $H 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && MAKEFLAGS=-j1 colcon build --packages-select pode_turn_band --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF 2>&1 | tail -8; exit ${PIPESTATUS[0]}' \
  && echo "== $(date +%T) TB 빌드 성공" || { echo "== $(date +%T) TB 빌드 실패: 2b 칸 건너뜀"; exit 4; }
