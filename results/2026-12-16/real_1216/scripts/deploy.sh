#!/usr/bin/env bash
# 이 브랜치 HEAD를 로봇에 보내고 빌드한 뒤 md5를 본다:  deploy.sh [로봇...]   (안 주면 두 대)
set -uo pipefail
source "$(dirname "$0")/common.sh"
[ $# -gt 0 ] || set -- $ROBOTS
cd "$KIT" || exit 1
[ -z "$(git status --porcelain --untracked-files=no)" ] || { echo "커밋 안 한 변경이 있다"; exit 1; }
rev=$(git rev-parse HEAD); say "== 배포 $rev → $*"
for r; do n=$(busy "$r"); [ "$n" = 0 ] || { say "$r: 도는 것이 있음('$n'). 멈춤"; exit 1; }; done
hosts=()
for r; do
  tools/real_pode/deploy.sh "pinky@${IP[$r]}" > "$RAW/deploy_$r.log" 2>&1 || { say "$r 배포 실패: $(tail -1 "$RAW/deploy_$r.log")"; exit 1; }
  on "$r" "echo $rev > ~/nav2fleet_ws/src/SOURCE_COMMIT" || exit 1
  hosts+=("pinky@${IP[$r]}")
done
pids=()
for r; do
  ssh "${SSH[@]}" "pinky@${IP[$r]}" 'cd ~/nav2fleet_ws && source /opt/ros/jazzy/setup.bash && colcon build --parallel-workers 2 --packages-skip pode_turn_band' \
    > "$RAW/build_$r.log" 2>&1 & pids+=($!)
done
bad=0; i=0
for r; do
  wait "${pids[$i]}" || bad=1; i=$((i + 1))
  say "$r 빌드: $(grep -E '^Summary|^Failed' "$RAW/build_$r.log" | tr '\n' ' ')"
  on "$r" 'ls -l ~/nav2fleet_ws/install/pode_pose_relay/lib/pode_pose_relay/pose_relay ~/nav2fleet_ws/install/pode_cmd_watchdog/lib/pode_cmd_watchdog/cmd_watchdog ~/nav2fleet_ws/install/pode_rpp_center/lib/libpode_rpp_center_plugin.so' > /dev/null || { say "$r: 새 실행 파일이 없다"; bad=1; }
done
"$K/md5_check.sh" "$rev" "${hosts[@]}" 2>&1 | tee -a "$LOG"; [ "${PIPESTATUS[0]}" = 0 ] || bad=1
say "== 배포 $([ $bad = 0 ] && echo 끝 || echo '실패(위 줄)')"; exit $bad
