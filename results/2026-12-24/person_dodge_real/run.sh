#!/usr/bin/env bash
# 사람 회피 실물 시험(README.md). 로봇에 닿는 명령은 사용자가 시작하라고 한 뒤에만 친다
#   run.sh check                    통합 시험 로봇 · 관제가 모두 내려갔는지 본다(읽기만)
#   run.sh deploy [podeN...]        새 폴더 ifp_dodge1224에 복사 · 빌드 · md5_check (안 주면 세 대)
#   TAG=1225_p1 run.sh up [podeN]   로봇을 켠다(카메라 송출까지). 이름을 주면 그 로봇만
#       앞에 ON="LOC_WATCH ..."을 적으면 12-25에 더한 기능 중 그것만 켠다(README "켤 스위치")
#   run.sh person podeN...          모형 확인(up 뒤, 관제 없이). 못 알아본 로봇은 다음 up부터 VISION_OFF로 뺀다
#   run.sh view | view-down         RViz
#   TAG=1225_s1 run.sh fleet [podeN]   관제 시작 = 로봇이 출발한다. Ctrl+C로 끝
#   run.sh stop                     바로 정지(닿음 등)
#   TAG=... run.sh down             내리고 기록을 가져온다
#   TAG=... run.sh judge --touch 0  판정표. 닿은 수는 눈으로 본 값
#   TAG=... run.sh cpu              down 뒤, 로봇 CPU(위치 잃음 확인이 쓴 몫 포함)와 새 기능의 기록만
#   TAG=... run.sh pack | push      bag 압축(90 MB씩) | 개인 저장소 가지에 올림
#   run.sh end                      시험을 다 마친 뒤 RViz와 통신 서버를 내린다
#   run.sh pc-build                 PC 관제 빌드(이미 해 둠)
set -uo pipefail
SELF=$(readlink -f "$0")
HERE=$(dirname "$SELF")
if [ "${1:-}" = stop ]; then   # 공통 값도 읽지 않고 바로 닿는다. 주소만 hosts.conf에서 키트가 읽는다
  { mkdir -p "${DATA:-$HERE/out}/raw" && date +%s > "${DATA:-$HERE/out}/raw/stop_mark"; } 2> /dev/null
  unset HOSTS PROFILE; CONF=$HERE/hosts.conf exec "${KIT_DIR:-$HOME/ros2camp/wt/team-it-dodge}/tools/real_pode/transport_cleaner/robots.sh" stop
fi
source "$HERE/common.sh"
cmd=${1:-}; [ $# -gt 0 ] && shift
STOP_MARK=$RAW/stop_mark T0=$(date +%s)
stopped() { [ "$(cat "$STOP_MARK" 2> /dev/null || echo 0)" -ge "$1" ]; }
case $cmd in
  up|fleet|down|judge|cpu|pack|push) [[ ${TAG:-} =~ ^12[0-9]{2}_[A-Za-z0-9_]+$ ]] || { echo "TAG=1225_... 가 필요하다"; exit 2; } ;;
esac
mkdir -p "$RAW" "$D/fleet" "$D/robot" "$D/person"
since() { awk -v r="$1" '$1 == r {print $2}' "$D/fleet/up_$TAG.txt"; }   # 이 판을 켠 때(로봇 시계)
known() { local r; for r; do [ -n "${ADDR[$r]:-}" ] || { echo "모르는 로봇: $r"; exit 2; }; done; }
log_has() { on "$1" "for _ in \$(seq 20); do f=\$(find logs -name 'launch_*.log' -newermt @$(since "$1")); [ -n \"\$f\" ] && grep -q '$2' \$f && exit 0; sleep 1; done; exit 1"; }
# 켜라고 한 새 기능이 로봇에서 정말 켜졌는지: 로봇 기록과 노드 값으로 본다
new_on() {
  local bad=0 got
  if [ "${LOC_WATCH:-}" = 1 ]; then log_has "$1" 'pose watch thread [0-9]' && say "$1 위치 잃음 확인 켜짐" || { say "!! $1: 위치 잃음 확인이 켜졌다는 기록이 없다"; bad=1; }; fi
  if [ -n "${PASS_MARGIN_M:-}" ] && [ "$1" = pode2 ]; then
    got="$(timeout 15 ros2 param get /pode2/peer_obstacles pass_margin_m 2> /dev/null) $(timeout 15 ros2 param get /pode2/global_costmap/global_costmap peer_layer.observation_sources 2> /dev/null)"
    [[ $got == *" $PASS_MARGIN_M "*" lane"* ]] && say "pode2 선 로봇 둘레 여유 $PASS_MARGIN_M m 켜짐" || { say "!! pode2: 선 로봇 둘레 여유가 켜지지 않았다('$got')"; bad=1; }
  fi
  return $bad
}
one() { [ $# -le 1 ] || { echo "한 대 이름만 주거나, 비우면 세 대"; exit 2; }; known "$@"; [ "${1:-}" != pode2 ] || { echo "한 대로 돌릴 때는 운반 로봇(pode1 · pode3)만"; exit 2; }; names=${1:-$ALL}; }
case $cmd in
  check)
    bad=0
    for r in $ALL; do
      out=$(raw "$r" 'echo "$('"$BUSY"')"; ps -eo user,etime,args | grep -E "[-]-ros-args|[r]os2 launch|[r]os2 bag|[g]st-launch|[c]olcon build" | cut -c1-110 | head -3
        echo "버퍼 $(cat /proc/sys/net/core/rmem_max) $(cat /proc/sys/net/core/rmem_default), 남은 공간 $(df -h --output=avail / | tail -1), $(vcgencmd measure_temp), ifp_dodge1224 $(cat ~/ifp_dodge1224/nav2fleet_ws/src/SOURCE_COMMIT 2> /dev/null | cut -c1-9 || true)$([ -d ~/ifp_dodge1224 ] || echo 없음)"
        for p in nav2_smac_planner nav2_mppi_controller vision_msgs; do [ -d /opt/ros/jazzy/share/$p ] || echo "없음: $p"; done') || { say "$r: 접속 안 됨"; bad=1; continue; }
      n=$(head -1 <<< "$out"); say "$r: 도는 프로그램 $n개. $(grep '^버퍼' <<< "$out")"
      [ "$n" = 0 ] || { sed -n '2,4p' <<< "$out" | grep -v '^버퍼'; bad=1; }
      ! grep '^없음:' <<< "$out" || bad=1
      grep -q '^버퍼 8388608 8388608' <<< "$out" || say "$r: 받기 버퍼가 8 MB가 아니다(다시 켜면 풀린다). README 1단계의 버퍼 명령을 친다"
    done
    # PC를 껐다 켜면 풀린다. 통신 서버는 뜰 때의 값을 쓰므로 up 전에 맞춘다
    pc_buf="$(cat /proc/sys/net/core/rmem_max) $(cat /proc/sys/net/core/rmem_default)"
    [ "$pc_buf" = "8388608 8388608" ] || { say "이 PC의 받기 버퍼가 8 MB가 아니다($pc_buf). README 1단계의 버퍼 명령을 이 PC에서도 친다"; bad=1; }
    on_pc=$(pgrep -af "$PC_BUSY" | cut -c1-120 | head -4); [ -z "$on_pc" ] || { say "이 PC에서 관제 · 카메라가 돈다:"; echo "$on_pc"; bad=1; }
    for r in $ALL; do [ -z "$(ss -uln "sport = :${PORT[$r]}" | tail -n +2)" ] || { say "카메라 포트 ${PORT[$r]}를 누가 쓴다"; bad=1; }; done
    pid_up ds || [ -z "$(ss -uln "sport = :${DISCOVERY_SERVER##*:}" | tail -n +2)" ] || { say "통신 서버 포트 ${DISCOVERY_SERVER##*:}를 누가 쓴다"; bad=1; }
    same_code || bad=1
    say "== 확인 $([ $bad = 0 ] && echo '통과: 배포해도 된다' || echo '멈춤: 위 줄을 먼저 정리한다')"; exit $bad ;;
  pc-build)
    [ -z "$(git -C "$KIT" status --porcelain --untracked-files=no)" ] && [ "$(git -C "$KIT" rev-parse HEAD)" = "$REV" ] || { echo "PC 코드가 정한 커밋이 아니다: $KIT"; exit 1; }
    mkdir -p "$B"; rm -f "$B/SOURCE_COMMIT"
    env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 bash -c "source /opt/ros/jazzy/setup.bash && cd '$KIT' &&
      colcon --log-base '$B/log' build --base-paths '$KIT' --build-base '$B/build' --install-base '$B/install' \
        --packages-up-to iponic_bringup fleet_manager fake_robots service_bridge fleet_gz_sim pode_vision pode_dock \
        --event-handlers console_cohesion- summary+" > "$B/build.log" 2>&1; rc=$?
    grep -E '^Summary|^Failed' "$B/build.log" | tail -3; [ $rc = 0 ] && echo "$REV" > "$B/SOURCE_COMMIT"; echo "PC 빌드 rc $rc"; exit $rc ;;
  deploy)
    [ $# -gt 0 ] || set -- $ALL
    known "$@"; same_code || exit 1; "$SELF" check || exit 1
    say "== 배포 ${REV:0:9} → $*"; at=(); others="find ~/nav2fleet_ws/src ~/nav2fleet_real ~/ifp_it1224/nav2fleet_ws/src ~/ifp_it1224/nav2fleet_real -type f -printf '%p %s %T@\n' 2> /dev/null | grep -v '/logs/\|/bags/' | sort | md5sum"
    for r; do
      at+=("${ADDR[$r]}:${DIR[$r]}"); raw "$r" "$others" > "$RAW/other_$r.before"
      raw "$r" "for p in ~/${DIR[$r]} ~/${DIR[$r]}/nav2fleet_ws ~/${DIR[$r]}/nav2fleet_real; do [ ! -L \$p ] || exit 1; done; rm -f ~/${DIR[$r]}/nav2fleet_ws/src/SOURCE_COMMIT" || { say "$r: 새 폴더가 다른 곳을 가리키는 링크이거나 접속이 안 된다"; exit 1; }
      "$KIT/tools/real_pode/deploy.sh" "${ADDR[$r]}:${DIR[$r]}" > "$RAW/deploy_$r.log" 2>&1 || { say "$r 복사 실패: $(tail -1 "$RAW/deploy_$r.log")"; exit 1; }
      say "$r 복사 끝, 빌드 시작"
    done
    pids=() bad=0 i=0
    for r; do on "$r" 'cd ~/nav2fleet_ws && source /opt/ros/jazzy/setup.bash && nice -n 5 colcon build --parallel-workers 2 --packages-skip pode_turn_band' > "$RAW/build_$r.log" 2>&1 & pids+=($!); done
    for r; do
      wait "${pids[$i]}" || bad=1; i=$((i + 1)); say "$r 빌드: $(grep -E '^Summary|^Failed' "$RAW/build_$r.log" | tr '\n' ' ')"
      raw "$r" "$others" > "$RAW/other_$r.after"; cmp -s "$RAW/other_$r.before" "$RAW/other_$r.after" || { say "!! $r: 배포하는 동안 다른 폴더(팀원 것 · ifp_it1224)가 바뀌었다. 누가 고쳤는지 먼저 본다"; bad=1; }
    done
    "$K/md5_check.sh" "$REV" "${at[@]}" 2>&1 | tee -a "$RAW/run.log"; [ "${PIPESTATUS[0]}" = 0 ] || bad=1
    # up은 이 파일을 보고 켠다: 빌드 · md5가 모두 맞을 때만 적는다
    [ $bad != 0 ] || for r; do on "$r" "echo $REV > ~/nav2fleet_ws/src/SOURCE_COMMIT" || bad=1; done
    say "== 배포 $([ $bad = 0 ] && echo 끝 || echo '실패: 위 줄을 본다')"; exit $bad ;;
  up)
    one "$@"; same_code || exit 1; SUPER=1 pc_env || exit 1
    [ ! -e "$D/fleet/up_$TAG.txt" ] || { echo "$TAG는 이미 썼다. 새 TAG를 준다"; exit 1; }
    VISION_OFF=$(off_of $names); export VISION_OFF
    [ "$names" = "$ALL" ] || [ -z "$VISION_OFF" ] || { say "$names는 모형을 못 알아본 로봇이라 회피를 볼 수 없다. 다른 운반 로봇으로 한다"; exit 1; }
    for r in $names; do
      n=$(raw "$r" "$BUSY") && [ "$n" = 0 ] || { say "$r에 도는 것이 있거나 접속이 안 된다('${n:-}'). 시작하지 않음"; exit 1; }
      [ "$(on "$r" 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')" = "$REV" ] || { say "$r에 깔린 커밋이 다르다: run.sh deploy $r"; exit 1; }
    done
    # 내린 지 60 s 안에 다시 켜면 Nav2 노드가 안 뜬 적이 있다(12-15)
    w=$(( $(cat "$RAW/last_down" 2> /dev/null || echo 0) + 60 - $(date +%s) )); [ $w -le 0 ] || { say "앞 판을 내린 지 60 s가 될 때까지 $w s 기다림"; sleep $w; }
    ds_up || exit 1
    for r in $names; do
      t=$(raw "$r" 'date +%s'); [[ $t =~ ^[0-9]+$ ]] || { say "$r 시각을 못 읽음: 시작하지 않음"; exit 1; }
      echo "$r $t 비전뺌=${VISION_OFF:-없음}"
    done > "$RAW/up.new" || exit 1
    mv "$RAW/up.new" "$D/fleet/up_$TAG.txt"; echo "${ON:-없음}" > "$D/fleet/on_$TAG.txt"
    say "== 켬 $TAG: $names (자리는 모두 북쪽: pode2 P-1, pode1 P-2, pode3 P-3). 회피를 뺀 로봇: ${VISION_OFF:-없음}. 켠 새 기능: ${ON:-없음}"
    ! stopped "$T0" || { say "준비하는 사이에 정지를 불렀다: 시작하지 않음"; exit 1; }
    if [ "$names" = "$ALL" ]; then "$K/robots.sh" start "$TAG"; else
      code=$(python3 "$HERE/swap.py" robots "$K/robots.sh" "$names") || { echo "$code"; exit 1; }
      bash -c "$code" "$K/robots.sh" start "$TAG"
    fi 2>&1 | tee "$RAW/start_$TAG.log"
    rc=${PIPESTATUS[0]}; bad=0
    ! stopped "$T0" || { say "켜는 사이에 정지를 불렀다: 모두 내린다"; "$SELF" down; exit 1; }
    [ "$rc" = 0 ] || { say "시작 실패(rc $rc): 켠 것을 내린다"; "$SELF" down; exit 1; }
    for r in $names; do
      camera_up "$r" || { say "$r 카메라 송출 실패: $(tail -1 "$RAW/camera_$r.log")"; bad=1; }
      say "$r 상태 · 배터리: $(state "$r")"
      new_on "$r" || bad=1
      [[ " $VISION_OFF " == *" $r "* ]] && continue
      # 스위치만 켜지고 지도를 못 받으면 회피가 돌지 않는다. 규칙이 실제로 켜졌는지 로봇 기록으로 본다
      want="movers $([ "${PERSON_MOVERS:-}" = 1 ] && echo on || echo off), room to turn $([ "${PERSON_TURN:-}" = 1 ] && echo on || echo off)"
      log_has "$r" "person dodge on: .*$want" \
        && say "$r 회피 규칙 켜짐($want)" || { say "!! $r: 회피 규칙이 켜졌다는 기록이 없거나 스위치가 다르다(원한 것: $want)"; bad=1; }
    done
    ! stopped "$T0" || { say "켜는 사이에 정지를 불렀다"; bad=1; }
    [ $bad = 0 ] || { say "준비 실패: 켠 것을 내린다"; "$SELF" down; exit 1; }
    say "== 준비 끝. 다음: 모형 확인이면 run.sh person $names, 주행이면 TAG=$TAG run.sh fleet$([ "$names" = "$ALL" ] || echo " $names")" ;;
  person)
    [ $# -gt 0 ] || { echo "로봇 이름을 준다: run.sh person pode1"; exit 2; }
    known "$@"; same_code || exit 1; SUPER=1 pc_env || exit 1
    [ -z "$(pgrep -f "$PC_BUSY")" ] || { say "관제나 카메라 받기가 돌고 있다. 관제를 끄고 한다"; exit 1; }
    for r; do
      rm -f "$(seen_file "$r")"
      camera_up "$r" || { say "$r 카메라 송출 실패"; continue; }
      bg "rx_$r" env -u ROS_SUPER_CLIENT ros2 launch pode_vision vision.launch.py "robot:=$r" "robots_file:=$KIT/config/robots.yaml" detector:=true "detector_python:=${VISION_PYTHON:-$HOME/vision_venv/bin/python3}"
      say "$r: 모형을 카메라 앞 0.5 ~ 0.7 m에 세우고 손을 뗀다. 검출이 뜨면 15 s를 잰다"
      python3 "$HERE/person_seen.py" "$r" > "$(seen_file "$r").new"
      grep -q '^합격\|^미달' "$(seen_file "$r").new" || echo "미달 $r: 확인 프로그램이 끝까지 돌지 못함($RAW/rx_$r.log)" > "$(seen_file "$r").new"
      date '+%F %T' >> "$(seen_file "$r").new"; mv "$(seen_file "$r").new" "$(seen_file "$r")"
      while read -r l; do say "$l"; done < "$(seen_file "$r")"; bg_down "rx_$r" INT; sleep 3
    done
    say "== 모형 확인 끝. 회피를 뺄 로봇: $(off_of $ALL)$([ -n "$(off_of $ALL)" ] || echo 없음)" ;;
  fleet)
    one "$@"; same_code || exit 1; pc_env || exit 1
    up=$D/fleet/up_$TAG.txt; [ -e "$up" ] && [ "$(cut -d' ' -f1 "$up" | paste -sd' ')" = "$names" ] || { say "TAG=$TAG run.sh up$([ "$names" = "$ALL" ] || echo " $names")을 먼저 한다"; exit 1; }
    for r in $names; do grep -q '^합격\|^미달' "$(seen_file "$r")" 2> /dev/null || { say "$r: 모형 확인 기록이 없다. run.sh person $r을 먼저 한다"; exit 1; }; done
    now=$(off_of $names); grep -q "비전뺌=${now:-없음}\$" "$up" || { say "모형 확인 결과가 로봇을 켠 뒤에 바뀌었다(지금 뺄 로봇: ${now:-없음}). 내렸다가 새 TAG로 다시 켠다"; exit 1; }
    ! stopped "$(date -r "$up" +%s)" || { say "켠 뒤에 정지를 불렀다. 새 TAG로 다시 켠다"; exit 1; }
    t=(); for r in $names; do t+=("/$r/state" "/$r/move_plan" "/$r/vision/detections" "/$r/vision/boxes" "/$r/camera/camera_info" "/$r/dock/_action/status"); done
    pid_up pc_bag || ROS_SUPER_CLIENT=TRUE bg pc_bag ros2 bag record -s mcap --include-hidden-topics -o "$D/pc_bag_$TAG" "${t[@]}"
    pid_up vision_load || bg vision_load python3 "$HERE/vision_load.py" "$D/fleet/vision_load_$TAG.csv" $names
    say "== 관제 시작 $TAG(${REV:0:9}, $names): 로봇이 출발한다"
    export OUT=$D/fleet TAG
    [ "$names" != "$ALL" ] || exec "$K/fleet.sh"
    code=$(python3 "$HERE/swap.py" fleet "$K/fleet.sh" "$names") || { echo "$code"; exit 1; }
    ROBOTS=$names exec bash -c "$code" "$K/fleet.sh" ;;
  view)
    "$SELF" view-down; SUPER=1 pc_env || exit 1; ds_up || exit 1
    bg fleet_view ros2 run fleet_gz_sim fleet_view --ros-args -p "robots:=[${ALL// /, }]" -p pose_source:=fleet
    bg fleet_map python3 "$HERE/../../2026-12-16/real_1216/scripts/fleet_map_pub.py" "$KIT/tools/real_pode/maps/arena_v7_fine.yaml"
    sed -e 's#/pode1/map#/fleet_view/map#' -e 's#X: 1.75#X: 1.0#' -e 's#Y: 1.25#Y: 0.5#' "$KIT/sim/fleet_gz_sim/rviz/fleet_view.rviz" > "$RAW/fleet_view.rviz"
    bg fleet_rviz rviz2 -d "$RAW/fleet_view.rviz" --ros-args -r __node:=fleet_rviz ;;
  view-down) for n in fleet_map fleet_view fleet_rviz; do bg_down $n; done ;;
  end) "$SELF" view-down; bg_down ds; say "== RViz와 통신 서버를 내림" ;;
  down)
    names=$(cut -d' ' -f1 "$D/fleet/up_$TAG.txt" 2> /dev/null | paste -sd' '); names=${names:-$ALL}
    "$K/robots.sh" stop 2>&1 | tee "$RAW/stop_$TAG.log"; rc=${PIPESTATUS[0]}; date +%s > "$RAW/last_down"; lost=
    bg_down pc_bag INT; bg_down vision_load; for r in $ALL; do bg_down "rx_$r" INT; done
    for r in $names; do
      camera_down "$r" || say "$r 송출을 못 끔"
      to=$D/robot/$r from=${ADDR[$r]}:${DIR[$r]}/nav2fleet_real; mkdir -p "$to"
      scp -q -r "${SSH[@]}" "$from/bags/$TAG" "$to/" || lost+=" $r:bag"
      scp -q "${SSH[@]}" "$from/logs/cpu_$TAG.csv" "$to/" || lost+=" $r:cpu"
      # 이 판을 켠 뒤에 쓰인 launch 기록만(앞 판 것이 섞이지 않게)
      log=$(on "$r" "find logs -name 'launch_*.log' -newermt @$(since "$r") | sort | tail -1"); [ -n "$log" ] && scp -q "${SSH[@]}" "$from/$log" "$to/launch_$TAG.log" || lost+=" $r:launch"
      on "$r" 'tar czf - params' > "$to/params_$TAG.tgz" || lost+=" $r:params"
      n=$(raw "$r" "$BUSY"); [ "$n" = 0 ] || rc=1; say "$r 남은 프로그램 ${n:-?}, bag $(du -sh "$to/$TAG" 2> /dev/null | cut -f1)"
    done
    [ -z "$lost" ] || { say "!! 못 가져온 기록:$lost (로봇에는 남아 있다)"; rc=1; }
    say "== 내림 $([ "$rc" = 0 ] && echo 끝 || echo '실패: 위 줄을 본다')"; exit "$rc" ;;
  judge) python3 "$HERE/judge.py" "$D" "$TAG" "$@"; exit $? ;;
  cpu) python3 "$HERE/judge.py" "$D" "$TAG" --cpu; exit $? ;;
  pack) bad=0  # 합치기: cat X.mcap.zst.part_* > X.mcap.zst
    while IFS= read -r -d '' f; do
      zstd -q -f --rm -12 "$f" || { say "압축 실패 $f"; bad=1; continue; }; f=$f.zst
      [ "$(stat -c %s "$f")" -le 90000000 ] || { split -b 90MB -d "$f" "$f.part_" && rm -f -- "$f"; } || { say "나누기 실패 $f"; bad=1; }
    done < <(find "$D" -path "*$TAG*" -name '*.mcap' -print0)
    find "$D" -path "*$TAG*" -name '*.mcap.zst*' -printf '%s %p\n'; exit $bad ;;
  push)
    [ -z "$(find "$D" -path "*$TAG*" -name '*.mcap')" ] || { echo "압축하지 않은 bag이 있다: run.sh pack 먼저"; exit 1; }
    big=$(find "$D" -type f -size +95M); [ -z "$big" ] || { echo "너무 큰 파일: $big"; exit 1; }
    cd "$HERE" && [[ $(git remote get-url origin) == *PJW-1/roscamp-pode-drive* ]] || { echo "origin이 개인 저장소가 아니다"; exit 1; }
    b=$(git branch --show-current); [ "$b" = test/real-dodge-2026-12-24 ] || { echo "가지가 다르다: $b"; exit 1; }
    git add -f -- . ':!*.pid' && git commit -q -m "data(real): 사람 회피 실물 시험 $TAG 기록(bag · 로그 · CPU · 관제)" || exit 1
    git push -u origin "$b" && say "push 끝: $(git rev-parse --short HEAD)" ;;
  *) sed -n 2,18p "$SELF"; exit 2 ;;
esac
