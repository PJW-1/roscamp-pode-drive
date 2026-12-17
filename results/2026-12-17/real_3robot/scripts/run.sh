#!/usr/bin/env bash
# 3대 실물 판(../plan.md). 로봇에 명령하는 줄은 사용자가 시작하라고 한 뒤에만 친다
# A. 새 pode3 하나(뜻은 ../step_a/README.md)
#   TAG=1217_a1 run.sh a check | stand | straight [--go] | spin [--go] | stop | fetch | judge
# B. 배포
#   run.sh pc-build             PC 관제 빌드(로봇 안 씀)
#   run.sh deploy [로봇...]      이 커밋을 로봇에 보내고 빌드하고 md5를 본다(안 주면 세 대)
#   run.sh imu                  로봇마다 IMU 점검(스택이 내려가 있을 때)
#   run.sh person [로봇...]      스택이 내려가 있을 때: 인간 모형이 카메라에 person으로 보이는지 로봇마다 한 번
# C. 주문 판(TAG=1217_c1처럼 판마다 새 이름. 앞 네 자리는 그날)
#   TAG=... run.sh up           스택 · 카메라를 켜고 준비를 본다(모형이 안 보인 로봇은 비전 없이). 안 되면 스스로 내린다
#   run.sh view                 관제 RViz(끄기: run.sh view-down)
#   TAG=... run.sh fleet        관제 시작 = 로봇 출발(Ctrl+C로 끝)
#   run.sh stop                 바로 정지(접촉 등)
#   TAG=... run.sh down         내리고 로봇 기록을 PC로 옮긴다
#   TAG=... run.sh judge        기준 표(압축 전에)
#   TAG=... run.sh pack         압축하고 90 MB씩 나눈다
#   TAG=... run.sh push         기록 가지(data/real-1217-3robot)에 커밋하고 push
set -uo pipefail
SELF=$(readlink -f "$0")   # pc_env가 작업 폴더를 바꾸므로 먼저 잡는다
source "$(dirname "$SELF")/common.sh"
cmd=${1:-}; [ $# -gt 0 ] && shift
# 정지는 이름 · 기록 폴더가 없어도 바로 닿아야 한다
T0=$(date +%s) STOP_MARK=$HOME/ros2camp/.real_1217_stop   # 준비(up) 확인을 하는 사이에 부른 정지도 시작을 막는다
case "$cmd ${1:-}" in "stop "*) date +%s > "$STOP_MARK"; exec "$K/robots.sh" stop ;; "a stop") exec "$HERE/step_a/run_step_a.sh" stop ;; esac
case $cmd in a|up|fleet|down|judge|pack|push)
  [[ ${TAG:-} =~ ^12[0-9]{2}_[A-Za-z0-9_]+$ ]] || { echo "TAG=1217_... 가 필요하다"; exit 2; } ;;
esac
case $cmd in pc-build|'') ;; *) data_tree || exit 1 ;; esac
give_up() { say "준비 실패($*): 켠 것을 내린다"; "$SELF" down; exit 1; }
case $cmd in
  pc-build)
    clean_tree || exit 1; rev=$(git -C "$KIT" rev-parse HEAD); mkdir -p "$B"
    echo "PC 빌드 $rev → $B ($(date +%T))"
    # 앞 작업 공간이 섞이지 않게 빈 환경에서 빌드한다
    env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 bash -c "source /opt/ros/jazzy/setup.bash && cd '$KIT' &&
      colcon --log-base '$B/log' build --base-paths '$KIT' --build-base '$B/build' --install-base '$B/install' \
        --packages-up-to iponic_bringup fleet_manager fake_robots service_bridge fleet_gz_sim pode_vision pode_dock \
        --event-handlers console_cohesion- summary+" > "$B/build.log" 2>&1; rc=$?
    grep -E '^Summary|^Failed|failed' "$B/build.log" | tail -4
    [ $rc = 0 ] && echo "$rev" > "$B/SOURCE_COMMIT"
    echo "PC 빌드 rc $rc ($(date +%T)), 코드 확인: $(pc_code) $(pc_code > /dev/null && echo 같음 || echo 다름)"; exit $rc ;;
  a) OUT=$D/step_a TAG=$TAG exec "$HERE/step_a/run_step_a.sh" "$@" ;;
  deploy)
    [ $# -gt 0 ] || set -- $ROBOTS
    clean_tree || exit 1
    cd "$KIT" || exit 1; rev=$(git rev-parse HEAD); say "== 배포 $rev → $*"
    for r; do [ -n "${ADDR[$r]:-}" ] || { say "모르는 로봇: $r"; exit 2; }; done
    for r; do n=$(ssh "${SSH[@]}" "${ADDR[$r]}" "ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch|[r]os2 bag|[c]olcon build'"); [ "$n" = 0 ] || { say "$r: 도는 것이 있음('$n'). 멈춤"; exit 1; }; done
    to=()
    for r; do
      at=${ADDR[$r]}${DIR[$r]:+:${DIR[$r]%/}}; to+=("$at")
      # 다른 사람 폴더는 앞뒤 목록 · 크기 · 시각을 견준다
      [ -z "${DIR[$r]}" ] || ssh "${SSH[@]}" "${ADDR[$r]}" "find ~/nav2fleet_ws/src ~/nav2fleet_real -type f -printf '%p %s %T@\n' 2> /dev/null | grep -v '/logs/\|/bags/' | sort | md5sum" > "$RAW/other_$r.before"
      tools/real_pode/deploy.sh "$at" > "$RAW/deploy_$r.log" 2>&1 || { say "$r 배포 실패: $(tail -1 "$RAW/deploy_$r.log")"; exit 1; }
      on "$r" "echo $rev > ~/nav2fleet_ws/src/SOURCE_COMMIT" || exit 1
    done
    pids=(); bad=0; i=0
    for r; do
      on "$r" 'cd ~/nav2fleet_ws && source /opt/ros/jazzy/setup.bash && colcon build --parallel-workers 2 --packages-skip pode_turn_band' \
        > "$RAW/build_$r.log" 2>&1 & pids+=($!)
    done
    for r; do
      wait "${pids[$i]}" || bad=1; i=$((i + 1))
      say "$r 빌드: $(grep -E '^Summary|^Failed' "$RAW/build_$r.log" | tr '\n' ' ')"
      on "$r" 'cd ~/nav2fleet_ws/install && ls -l pode_pose_relay/lib/pode_pose_relay/pose_relay pode_cmd_watchdog/lib/pode_cmd_watchdog/cmd_watchdog pode_rpp_center/lib/libpode_rpp_center_plugin.so' > /dev/null || { say "$r: 새 실행 파일이 없다"; bad=1; }
      on "$r" 'source /opt/ros/jazzy/setup.bash; ros2 pkg prefix nav2_mppi_controller && command -v gst-launch-1.0 && gst-inspect-1.0 libcamerasrc' > "$RAW/tools_$r.log" 2>&1 || { say "$r: MPPI 또는 카메라 송출 도구가 없다($RAW/tools_$r.log)"; bad=1; }
      [ -z "${DIR[$r]}" ] || { ssh "${SSH[@]}" "${ADDR[$r]}" "find ~/nav2fleet_ws/src ~/nav2fleet_real -type f -printf '%p %s %T@\n' 2> /dev/null | grep -v '/logs/\|/bags/' | sort | md5sum" > "$RAW/other_$r.after"
        cmp -s "$RAW/other_$r.before" "$RAW/other_$r.after" && say "$r: 다른 사람 폴더 그대로" || { say "!! $r: 배포하는 동안 다른 사람 폴더가 바뀌었다. 그 사람이 고친 것인지 먼저 확인한다"; bad=1; }; }
    done
    "$K/md5_check.sh" "$rev" "${to[@]}" 2>&1 | tee -a "$RAW/run.log"; [ "${PIPESTATUS[0]}" = 0 ] || bad=1
    say "== 배포 $([ $bad = 0 ] && echo 끝 || echo '실패(위 줄)')"; exit $bad ;;
  person)
    [ $# -gt 0 ] || set -- $ROBOTS
    for r; do [ -n "${ADDR[$r]:-}" ] || { say "모르는 로봇: $r"; exit 2; }; done
    for r; do rm -f "$D/person/$r.txt"; done   # 확인을 못 마치면 앞 확인의 기록으로 켜지 않게
    code=$(pc_code) || { say "PC 코드가 이 커밋과 다르다($code): run.sh pc-build를 먼저 한다"; exit 1; }
    SUPER=1 pc_env || exit 1
    ds_up; mkdir -p "$D/person"; bad=0
    for r; do
      n=$(busy "$r"); [ "$n" = 0 ] || { say "$r에 도는 것이 있음('$n'): 건너뜀"; bad=1; continue; }
      camera_up "$r"; bg "rx_$r" env -u ROS_SUPER_CLIENT ros2 launch pode_vision vision.launch.py "robot:=$r" detector:=true "detector_python:=$VPY"
      say "$r 카메라 앞 0.5 ~ 1 m에 모형을 세운다. 검출이 뜨면 15 s 센다"
      python3 "$HERE/scripts/person_seen.py" "$r" > "$D/person/$r.txt" 2>> "$RAW/person_$r.log" || bad=1
      echo "$(date '+%F %T')" >> "$D/person/$r.txt"; say "$(head -1 "$D/person/$r.txt")"
      bg_down "rx_$r" INT; camera_down "$r"
      has_vision_msgs "$r" || { say "$r: vision_msgs가 없다. 로봇에는 깔지 않으므로 이 로봇은 비전 없이 간다"; bad=1; }
    done
    say "== 모형 확인 끝$([ $bad = 0 ] || echo '. 안 보이거나 빠진 로봇은 up이 비전 없이 켠다')" ;;
  imu) "$K/robots.sh" imu-check 2>&1 | tee "$RAW/imu_check.log"; exit "${PIPESTATUS[0]}" ;;
  up)
    code=$(pc_code) || { say "PC 관제 코드가 이 커밋과 다르다($code): run.sh pc-build를 먼저 한다"; exit 1; }
    SUPER=1 pc_env || exit 1
    rev=$(git -C "$KIT" rev-parse HEAD)
    for r in $ROBOTS; do
      n=$(busy "$r"); [ "$n" = 0 ] || { say "$r에 도는 것이 있음('$n'): 시작하지 않음"; exit 1; }
      got=$(on "$r" 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')
      git -C "$KIT" diff --quiet "${got:-없음}" "$rev" -- pode interfaces tools/real_pode ':!*.md' 2> /dev/null || { say "$r에 깔린 커밋(${got:-없음})의 코드가 이 커밋과 다르다: run.sh deploy $r"; exit 1; }
    done
    for r in $ROBOTS; do on "$r" 'date +%s' > "$D/fleet/up_${TAG}_$r.txt" || { say "$r 시각을 못 읽음"; exit 1; }; done
    VISION_OFF=$(vision_off 2> >(while read -r l; do say "$l"; done)); export VISION_OFF
    echo "${VISION_OFF:-없음}" > "$D/fleet/vision_off_$TAG.txt"
    ds_up
    say "== 준비 $TAG: $ROBOTS (청소 pode2 P-1, 운반 pode1 P-2, 운반 pode3 P-3)"
    for r in $ROBOTS; do say "$r $(on "$r" 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp; vcgencmd get_throttled' | tr '\n' ' ')"; done
    [ "$(cat "$STOP_MARK" 2> /dev/null || echo 0)" -lt "$T0" ] || { say "준비하는 사이에 정지를 불렀다: 시작하지 않음"; exit 1; }
    "$K/robots.sh" start "$TAG" 2>&1 | tee "$RAW/start_$TAG.log"; rc=${PIPESTATUS[0]}
    [ "$rc" = 0 ] || give_up "robots.sh start rc $rc"
    for r in $ROBOTS; do
      camera_up "$r"; bg "rx_$r" env -u ROS_SUPER_CLIENT ros2 launch pode_vision vision.launch.py "robot:=$r"
    done
    sleep 10; bad=0
    for r in $ROBOTS; do
      hz=$(timeout 12 ros2 topic hz "/$r/camera/image_raw" --window 40 2>&1 | sed -n 's/^average rate: *//p' | tail -1); st=$(state "$r")
      say "$r 카메라 ${hz:-없음} Hz, 상태 '$st'"
      awk -v h="${hz:-0}" 'BEGIN{exit !(h >= 15 && h <= 19)}' && [ "$st" = IDLE ] || bad=1
    done
    list=$(timeout 20 ros2 action list 2> /dev/null)
    for r in $ROBOTS; do grep -qx "/$r/dock" <<< "$list" && { say "$r: 관제 전부터 /$r/dock 서버가 있다"; bad=1; }; done
    [ $bad = 0 ] || give_up "카메라 · 상태 · 도킹 서버 확인"
    say "== 준비 통과. 다음: TAG=$TAG run.sh fleet" ;;
  view)
    "$SELF" view-down; SUPER=1 pc_env || exit 1; ds_up
    S16=$KIT/results/2026-12-16/real_1216/scripts
    bg fleet_view ros2 run fleet_gz_sim fleet_view --ros-args -p "robots:=[${ROBOTS// /, }]" -p pose_source:=fleet
    bg fleet_map python3 "$S16/fleet_map_pub.py" "$KIT/tools/real_pode/maps/arena_v7_fine.yaml"
    sed -e 's#/pode1/map#/fleet_view/map#' -e 's#X: 1.75#X: 1.0#' -e 's#Y: 1.25#Y: 0.5#' "$KIT/sim/fleet_gz_sim/rviz/fleet_view.rviz" > "$RAW/fleet_view.rviz"
    bg fleet_rviz rviz2 -d "$RAW/fleet_view.rviz" --ros-args -r __node:=fleet_rviz
    RVIZ_MODE=overview bg rviz "$KIT/tools/real_pode/rviz_pc.sh" $ROBOTS ;;
  view-down) for n in fleet_map fleet_view fleet_rviz rviz; do bg_down $n; done ;;
  fleet)
    unset SUPER; code=$(pc_code) || { say "PC 관제 코드가 이 커밋과 다르다($code): 관제를 띄우지 않음"; exit 1; }
    pc_env || exit 1
    t=(); for r in $ROBOTS; do t+=("/$r/dock/_action/feedback" "/$r/dock/_action/status" "/$r/camera/camera_info" "/$r/state" "/$r/move_plan" "/$r/vision/detections" "/$r/vision/boxes"); done
    "$K/vision.sh" check $ROBOTS || { say "검출 노드를 띄울 수 없다(위 이유): 이 판은 비전 없이 간다"; export VISION_LINK=0; }
    # 관제가 거절돼 같은 TAG로 다시 부를 때만 이미 도는 기록을 그대로 쓴다
    [ -e "$D/pc_bag_$TAG" ] || { bg_down pc_bag INT; bg_down vision_load; }
    pid_up pc_bag || ROS_SUPER_CLIENT=TRUE bg pc_bag ros2 bag record -s mcap --include-hidden-topics -o "$D/pc_bag_$TAG" "${t[@]}"
    pid_up vision_load || bg vision_load python3 "$HERE/scripts/vision_load.py" "$D/fleet/vision_load_$TAG.csv" $ROBOTS
    { git -C "$KIT" rev-parse HEAD; echo "PC 빌드 $code"; } > "$D/fleet/commit_$TAG.txt"
    say "== 관제 시작 $TAG ($(head -1 "$D/fleet/commit_$TAG.txt" | cut -c1-9))"
    OUT=$D/fleet TAG=$TAG exec "$K/fleet.sh" ;;
  down)
    "$K/robots.sh" stop 2>&1 | tee "$RAW/stop_$TAG.log"; rc=${PIPESTATUS[0]}; lost=
    for r in $ROBOTS; do bg_down "rx_$r" INT; done; bg_down pc_bag INT; bg_down vision_load
    for r in $ROBOTS; do
      camera_down "$r"; mkdir -p "$D/robot/$r"; from=${ADDR[$r]}:${DIR[$r]}nav2fleet_real
      scp -q -r "${SSH[@]}" "$from/bags/$TAG" "$D/robot/$r/" || lost+=" $r:bag"
      scp -q "${SSH[@]}" "$from/logs/cpu_$TAG.csv" "$D/robot/$r/" || lost+=" $r:cpu"
      log=$(on "$r" 'ls -t logs/launch_*.log | head -1'); scp -q "${SSH[@]}" "$from/$log" "$D/robot/$r/${TAG}_$(basename "$log")" || lost+=" $r:launch"
      at=$(cat "$D/fleet/up_${TAG}_$r.txt" 2> /dev/null) && robot_files "$r" "$at" "$D/robot/$r/files_$TAG" || lost+=" $r:files"
      n=$(busy "$r"); [ "$n" = 0 ] || rc=1
      say "$r 남은 프로세스 $n, bag $(du -sh "$D/robot/$r/$TAG" 2> /dev/null | cut -f1)"
    done
    [ "$rc" = 0 ] && bg_down ds
    [ -z "$lost" ] || { say "!! 못 옮긴 기록:$lost (로봇에는 남아 있다)"; rc=1; }
    say "== 내림 $([ "$rc" = 0 ] && echo 끝 || echo '실패: 위 줄을 본다')"; exit "$rc" ;;
  judge) source /opt/ros/jazzy/setup.bash; python3 "$HERE/scripts/judge.py" "$D" "$TAG" --kit "$KIT" --robots $ROBOTS | tee "$D/judge_$TAG.md"; exit "${PIPESTATUS[0]}" ;;
  pack) bad=0  # 합치기: cat X.mcap.zst.part_* > X.mcap.zst
    while IFS= read -r -d '' f; do
      zstd -q -f --rm -12 "$f" || { say "압축 실패 $f"; bad=1; continue; }
      f=$f.zst
      [ "$(stat -c %s "$f")" -le 90000000 ] || { split -b 90MB -d "$f" "$f.part_" && rm -f -- "$f"; } || { say "나누기 실패 $f"; bad=1; }
    done < <(find "$D" -path "*$TAG*" -name '*.mcap' -print0)
    find "$D" -path "*$TAG*" -name '*.mcap.zst*' -printf '%s %p\n'; exit $bad ;;
  push)
    [ -z "$(find "$D" -path "*$TAG*" -name '*.mcap')" ] || { echo "압축하지 않은 bag이 있다: run.sh pack 먼저"; exit 1; }
    big=$(find "$D" -type f -size +95M); [ -z "$big" ] || { echo "너무 큰 파일: $big"; exit 1; }
    cd "$DATA" && rm -f "$RAW"/*.pid.old && git add -f -- "results/2026-12-17/real_3robot" ':!*.pid' || exit 1
    git commit -q -m "data(real): 3대 실물 판 $TAG 기록(bag · 로그 · CPU · 관제)" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>" || exit 1
    git push -u origin "$DATA_BRANCH" && say "push 끝: $(git rev-parse --short HEAD)" ;;
  *) sed -n 2,20p "$SELF"; exit 2 ;;
esac
