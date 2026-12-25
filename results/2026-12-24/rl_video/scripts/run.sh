#!/usr/bin/env bash
# RL 영상 촬영(pode2 한 대, README.md). 로봇이 움직이는 것은 film과 go뿐이고, 둘 다 자리를 확인한 뒤에만 간다
#   run.sh prep       준비 한 번에: check → deploy(복사 · 빌드 · md5). 로봇은 움직이지 않는다
#   run.sh film       촬영 한 번에: up → 자리 확인 → Enter → go → down. Ctrl+C면 멈추고 내린다
# 아래는 위 둘이 부르는 단계다. 하나씩 쳐도 된다
#   run.sh check      로봇을 누가 쓰는지, 설치 · 용량 · 받기 버퍼를 본다(읽기만)
#   run.sh deploy     새 폴더 ~/ifp_rl1224에 복사 · 빌드 · md5 확인. 로봇을 누가 쓰고 있으면 멈춘다
#   run.sh up [TAG]   bag을 켜고 로봇을 띄운다(움직이지 않는다). TAG를 안 주면 월일_rl_시각
#   run.sh where      로봇과 상자가 정한 자리에 있는지 스캔으로 본다(움직이지 않는다)
#   run.sh go         출발. Ctrl+C면 goal을 취소하고 바로 내린다
#   run.sh stop       바로 멈춘다(다른 터미널에서. 바퀴 힘까지 끈다)
#   run.sh down       내리고 bag · 로그를 가져온다
#   run.sh view       RViz
set -uo pipefail
source "$(dirname "$(readlink -f "$0")")/common.sh"
cmd=${1:-}; [ $# -gt 0 ] && shift
[ -n "${TAG:-}" ] || TAG=$(cat "$runs/tag" 2> /dev/null || true)
ESTOP='stat -c %s logs/estop.log 2> /dev/null || echo 0'   # 정지 기록의 크기
FRESH=(--no-daemon --spin-time 3)   # PC에 남은 옛 ros2 데몬은 이 서버의 토픽을 못 볼 수 있다
need_tag() { [[ ${TAG:-} =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "먼저 run.sh up을 한다"; exit 2; }; }
code_diff() { git -C "$REPO" diff --quiet "$1" HEAD -- "${CODE[@]}" 2> /dev/null && [ -z "$(git -C "$REPO" status --porcelain -- "${CODE[@]}")" ]; }

busy() {  # 0: 비어 있음, 1: 누가 씀, 2: 접속 안 됨
  local b; b=$(raw "$BUSY; true") || { say "$R에 접속이 안 된다"; return 2; }
  [ -z "$b" ] && return 0
  say "pode2를 누가 쓰고 있다($(wc -l <<< "$b")개). 먼저 시작한 셋:"; sort -k3 <<< "$b" | head -3 | tee -a "$runs/run_${TAG:-setup}.log"; return 1
}

stop_now() {  # 열어 둔 연결과 새 연결로 함께 보낸다. 둘 중 하나만 닿아도 된다
  # 늦게 닿은 쪽은 앞의 것이 끝나기를 기다린다: 바퀴를 세우는 중인 bringup에 신호를 또 보내지 않게
  local c="export HOME=\"\$HOME/$DIR\"; cd ~/nav2fleet_real || exit 1; mkdir -p logs; date +%s >> logs/estop.log; echo '정지 명령이 로봇에 닿음(다 내려가는 데 최대 20 s)'; flock -w 30 logs/stop.lock ./stop.sh" f
  f=$(mktemp)   # 연결마다 끝 코드를 한 줄씩 쓴다
  (ssh "${SSH[@]}" -S "$MUX" -o ControlMaster=no "$R" "$c"; echo $? >> "$f") &
  (ssh "${SSH[@]}" -S none "$R" "$c"; echo $? >> "$f") &
  for _ in $(seq 400); do   # 하나라도 성공하면 다른 쪽은 기다리지 않는다
    ! grep -qx 0 "$f" && [ "$(wc -l < "$f")" -lt 2 ] || break; sleep 0.1
  done
  if grep -qx 0 "$f"; then rm -f "$f"; say "== 멈춤(로봇 묶음을 내림). 기록은 run.sh down으로 가져온다"; return 0; fi
  rm -f "$f"
  say "!!! 정지가 닿지 않았다. 로봇을 들어 올리고 전원을 끈다 !!!"; return 1
}

case $cmd in
  check)
    busy; b=$?; [ $b != 2 ] || exit 1
    raw 'source /opt/ros/jazzy/setup.bash; for p in onnxruntime_vendor nav2_rotation_shim_controller; do ros2 pkg prefix $p > /dev/null 2>&1 && echo "$p 있음" || echo "$p 없음"; done
      echo "남은 공간 $(df -h --output=avail / | tail -1), $(vcgencmd measure_temp), $(vcgencmd get_throttled), 받기 버퍼 $(cat /proc/sys/net/core/rmem_max)"
      echo "~/'$DIR': $(cat ~/'$DIR'/nav2fleet_ws/src/SOURCE_COMMIT 2> /dev/null || echo 아직 없음)"' | tee -a "$runs/run_${TAG:-setup}.log"
    say "== 확인: $([ $b = 0 ] && echo '비어 있음. 배포해도 된다' || echo '쓰는 중. 배포하지 않는다')"; exit $b ;;

  deploy)
    busy || { say "== 배포하지 않음"; exit 1; }
    [ -z "$(git -C "$REPO" status --porcelain -- "${CODE[@]}")" ] || { say "커밋하지 않은 코드가 있다"; exit 1; }
    rev=$(git -C "$REPO" rev-parse HEAD); say "== 배포 ${rev:0:9} → $R:~/$DIR"
    others="find ~/nav2fleet_ws/src ~/nav2fleet_real ~/ifp_it*/nav2fleet_ws/src ~/ifp_it*/nav2fleet_real -type f -printf '%p %s %T@\n' 2> /dev/null | grep -v '/logs/\|/bags/' | sort | md5sum"
    before=$(raw "$others")
    # 안쪽이 다른 폴더로 가는 링크면 그 폴더에 쓰게 된다
    raw "[ ! -L ~/$DIR/nav2fleet_ws ] && [ -z \"\$(find ~/$DIR/nav2fleet_ws ~/$DIR/nav2fleet_real ~/$DIR/nav2fleet_ws/src/ -maxdepth 4 -type l -not -path '*/log/*' -not -path '*/build/*/*' -not -path '*/install/*/*' 2> /dev/null)\" ] && [ ! -L ~/$DIR ] && rm -f ~/$DIR/nav2fleet_ws/src/SOURCE_COMMIT" || { say "~/$DIR가 링크이거나 접속이 안 된다"; exit 1; }
    # 기대는 패키지를 먼저 둘씩 빌드한다. RL 패키지는 메모리를 많이 써서 deploy.sh가 코어 하나로 빌드한다
    timeout 300 "$KIT/deploy.sh" "$R:$DIR" > "$runs/deploy.log" 2>&1 || { say "복사 실패: $(tail -1 "$runs/deploy.log")"; exit 1; }
    say "복사 끝. 빌드한다"
    on "cd ~/nav2fleet_ws && source /opt/ros/jazzy/setup.bash && nice -n 5 colcon build --parallel-workers 2 --packages-select $PKGS --cmake-args -DBUILD_TESTING=OFF" > "$runs/build.log" 2>&1
    rc=$?; say "빌드: $(grep -E '^Summary|^Failed' "$runs/build.log" | tr '\n' ' ')"; [ $rc = 0 ] || exit 1
    busy || { say "== 멈춤: 그 사이 다른 시험이 시작했다. 비면 deploy를 다시 한다(빌드한 것은 남는다)"; exit 1; }
    WITH_RL=1 timeout 1200 "$KIT/deploy.sh" "$R:$DIR" >> "$runs/deploy.log" 2>&1 || { say "RL 빌드 실패: $(tail -1 "$runs/deploy.log")"; exit 1; }
    bad=0
    "$KIT/transport_cleaner/md5_check.sh" "$rev" "$R:$DIR" 2>&1 | tee -a "$runs/run_setup.log"; [ "${PIPESTATUS[0]}" = 0 ] || bad=1
    # md5_check.sh는 RL 패키지를 보지 않는다. 소스와 설치된 정책을 따로 본다
    want=$(cd "$REPO" && git ls-files pode/pode_rl_controller | LC_ALL=C sort | xargs md5sum | md5sum)
    got=$(on 'cd ~/nav2fleet_ws/src && find pode/pode_rl_controller -type f | LC_ALL=C sort | xargs md5sum | md5sum')
    [ "$want" = "$got" ] || { say "RL 패키지가 다르다"; bad=1; }
    want=$(md5sum < "$REPO/pode/pode_rl_controller/policies/$POLICY/policy.onnx")
    got=$(on "md5sum < ~/nav2fleet_ws/install/pode_rl_controller/share/pode_rl_controller/policies/$POLICY/policy.onnx")
    [ "$want" = "$got" ] && say "정책 $POLICY 같음 (${want:0:12})" || { say "설치된 정책이 다르다"; bad=1; }
    [ "$before" = "$(raw "$others")" ] || { say "!! 배포하는 동안 다른 폴더(통합 시험 등)가 바뀌었다. 누가 고쳤는지 먼저 본다"; bad=1; }
    [ $bad != 0 ] || on "echo $rev > ~/nav2fleet_ws/src/SOURCE_COMMIT" || bad=1
    say "== 배포 $([ $bad = 0 ] && echo 끝 || echo '실패: 위 줄을 본다')"; exit $bad ;;

  up)
    TAG=${1:-$(date +%m%d_rl_%H%M%S)}; need_tag; mkdir -p "$out/logs" "$runs"
    busy || { say "== 띄우지 않음"; exit 1; }
    have=$(on 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT' 2> /dev/null); [ -n "$have" ] && code_diff "$have" || { say "로봇의 코드(${have:-없음})가 지금 것과 다르다: run.sh deploy"; exit 1; }
    on "[ ! -e bags/$TAG ] && [ ! -e logs/cancel_$TAG ]" && [ ! -e "$out/$TAG" ] || { say "$TAG를 이미 썼다"; exit 1; }
    pcenv || exit 1
    if [ "$DISCOVERY_SERVER" != off ] && ! ss -uln | grep -q ":${DISCOVERY_SERVER##*:} "; then
      setsid nohup "$REPO/tools/net/discovery_server.sh" 0 "${DISCOVERY_SERVER##*:}" > "$runs/ds.log" 2>&1 < /dev/null & echo $! > "$runs/ds.pid"; sleep 3
      ss -uln | grep -q ":${DISCOVERY_SERVER##*:} " || { say "통신 서버를 못 띄움: $(tail -1 "$runs/ds.log")"; exit 1; }
    fi
    echo "$TAG" > "$runs/tag"
    say "== $TAG 올림: $POLICY, 출발 ($START), 코드 ${have:0:9}, $START_ENV"
    say "$(raw 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"
    die() { say "멈춤: $*"; say "켠 것을 내린다"; "$HERE/run.sh" down; exit 1; }
    trap 'die "Ctrl+C"' INT TERM HUP
    # 띄우는 중에 다른 터미널에서 stop을 쳤으면 뜬 뒤에라도 내린다
    e0=$(on "$ESTOP"); same() { [ "$(on "$ESTOP")" = "$e0" ] || die "띄우는 중에 정지 명령이 있었다"; }
    on "./bag_record.sh start $NS $TAG" 2>&1 | tee -a "$runs/run_$TAG.log"; [ "${PIPESTATUS[0]}" = 0 ] || die "bag을 켜지 못했다"
    on "setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_$TAG.csv --interval 1 --match component_container --match pode_fsm \
        > logs/cpu_$TAG.log 2>&1 < /dev/null & echo \$! > logs/cpu_$TAG.pid" || die "CPU 기록을 켜지 못했다"
    # down이 취소 표시를 남기면, PC와 끊긴 뒤에 늦게 뜬 묶음도 로봇이 스스로 내린다
    on "c=logs/cancel_$TAG; [ ! -e \$c ] || exit 1; $START_ENV ./start.sh $NS $START; r=\$?; [ ! -e \$c ] || flock -w 30 logs/stop.lock ./stop.sh >> logs/cancel.log 2>&1; exit \$r" 2>&1 | tee -a "$runs/run_$TAG.log"; [ "${PIPESTATUS[0]}" = 0 ] || die "start.sh 실패"
    same
    say "Nav2가 뜨기를 기다린다(최대 180 s)"; ok=0 st=; end=$((SECONDS + 180))
    while [ $SECONDS -lt $end ]; do
      st=$(timeout 12 ros2 topic echo "/$NS/state" --once "${FRESH[@]}" --qos-reliability best_effort --field state 2> /dev/null | head -1)
      on 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && die "launch 로그에 실패 줄이 있다"
      [ "$st" = IDLE ] && { ok=1; break; }; sleep 3
    done
    [ $ok = 1 ] || die "180 s 안에 IDLE이 되지 않았다(마지막 상태 ${st:-없음})"
    n=$(on "grep -o -E 'FollowPathRL [A-Za-z]+: policy [^ ]*/$POLICY/? \\(obs' \"\$(ls -t logs/launch_*.log | head -1)\" | sort -u | wc -l")
    [ "${n:-0}" -ge 2 ] || die "RL 정책을 읽은 줄이 없다"
    same; trap - INT TERM HUP
    say "정책 읽음. 배터리 $(timeout 12 ros2 topic echo "/$NS/battery/percent" --once "${FRESH[@]}" --field data 2> /dev/null | head -1) %"
    [ -n "${IN_FILM:-}" ] || python3 "$HERE/where.py" "$NS" "$START" "$BOXES" 2>&1 | tee -a "$runs/run_$TAG.log"   # film은 이어서 where를 부른다
    # 정지 명령이 쓸 연결을 미리 연다
    ssh -S "$MUX" -O exit "$R" 2> /dev/null; ssh "${SSH[@]}" -S "$MUX" -o ControlMaster=yes -fN "$R" || say "미리 여는 연결 실패(정지는 새 연결로 간다)"
    say "== 준비 끝. 아직 움직이지 않는다${IN_FILM:-. 자리 확인이 '다름'이면 고쳐 놓고 run.sh where. 출발은 run.sh go}" ;;

  where) need_tag; pcenv || exit 1; python3 "$HERE/where.py" "$NS" "$START" "$BOXES" 2>&1 | tee -a "$runs/run_$TAG.log"; exit "${PIPESTATUS[0]}" ;;

  go)
    need_tag; pcenv || exit 1
    exec 9> "$runs/go.lock"; flock -n 9 || { say "go가 이미 돌고 있다"; exit 1; }
    cut=; trap 'cut=1' INT TERM HUP   # Ctrl+C는 go.py가 먼저 받아 goal을 취소하고, 끝나면 아래에서 내린다
    if [ "${SKIP_WHERE:-0}" != 1 ]; then
      python3 "$HERE/where.py" "$NS" "$START" "$BOXES" 2>&1 | tee -i -a "$runs/run_$TAG.log"
      ok=${PIPESTATUS[0]}; [ -z "$cut" ] || { say "Ctrl+C: 출발하기 전이다"; stop_now; exit 130; }
      [ "$ok" = 0 ] || { say "== 출발하지 않음: 자리가 다르다. 고쳐 놓고 다시 친다(그래도 가려면 SKIP_WHERE=1 run.sh $([ -n "${IN_FILM:-}" ] && echo film || echo go))"; exit 4; }   # 4: 자리가 달라 출발하지 않음
    fi
    rl_lines() { on 'grep -c "| policy goal" "$(ls -t logs/launch_*.log | head -1)"'; }   # 회전이 아니라 정책이 몬 줄만
    n0=$(rl_lines)
    read -r -a s <<< "$START"; read -r -a g <<< "$GOAL"
    say "== 출발 $TAG"
    # 여기까지 오는 사이에 친 Ctrl+C는 go.py가 받지 못했다. 이 줄과 go.py 사이에 다른 것을 넣지 않는다
    [ -z "$cut" ] || { say "Ctrl+C: 출발하기 전이다"; stop_now; exit 130; }
    python3 "$HERE/go.py" "$NS" --start "${s[@]}" --goal "${g[@]}" > >(tee -i -a "$runs/run_$TAG.log") 2>&1; rc=$?
    [ $rc -le 1 ] || { stop_now; exit $rc; }   # 130 Ctrl+C, 3 goal이 남았을 수 있음
    n=$(($(rl_lines) - ${n0:-0}))
    [ "$n" -gt 0 ] && say "RL이 몰았다(추론 기록 ${n}줄)" || say "!! RL 추론 기록이 없다. RPP로 달렸을 수 있다"
    say "== 끝(끝 코드 $rc)${IN_FILM:-. 이제 run.sh down}"; exit $rc ;;

  stop) stop_now ;;

  down)
    need_tag; mkdir -p "$out/logs"; bad=0; say "== 내리는 중 $TAG"
    # 띄우는 중에 끊겼으면 로봇의 start.sh가 아직 돌 수 있다. 취소 표시를 먼저 남기고, 도는 것이 끝난 뒤에 내린다
    on "mkdir -p logs; touch logs/cancel_$TAG; t=\$?; flock -w 120 logs/start.lock true; w=\$?; flock -w 30 logs/stop.lock ./stop.sh && [ \$t\$w = 00 ]" 2>&1 | tee -a "$runs/run_$TAG.log"; [ "${PIPESTATUS[0]}" = 0 ] || { bad=1; say "!!! 로봇에 묶음이 남았을 수 있다. 한 번 더 run.sh down !!!"; }
    on "[ -s logs/cpu_$TAG.pid ] || exit 0; p=\$(cat logs/cpu_$TAG.pid); tr '\\0' ' ' 2> /dev/null < /proc/\$p/cmdline | grep -qF 'cpu_log.py --out logs/cpu_$TAG.csv' && kill -INT \$p; rm -f logs/cpu_$TAG.pid; sleep 1"
    on './bag_record.sh stop' 2>&1 | tee -a "$runs/run_$TAG.log"; [ "${PIPESTATUS[0]}" = 0 ] || { bad=1; say "!!! bag이 마무리되지 않았다 !!!"; }
    from=$R:$DIR/nav2fleet_real
    scp -q "${SSH[@]}" -r "$from/bags/$TAG" "$out/" && [ -f "$out/$TAG/metadata.yaml" ] || { bad=1; say "!!! bag을 다 가져오지 못했다 !!!"; }
    log=$(on 'ls -t logs/launch_*.log | head -1')
    for f in "logs/cpu_$TAG.csv" "logs/bag_$TAG.log" "$log"; do scp -q "${SSH[@]}" "$from/$f" "$out/logs/" || { bad=1; say "못 가져옴: $f"; }; done
    left=$(raw "$BUSY; true" | wc -l); [ "$left" = 0 ] || bad=1
    say "남은 프로그램 $left개, bag $(du -sh "$out/$TAG" 2> /dev/null | cut -f1), $out/$TAG"
    ssh -S "$MUX" -O exit "$R" 2> /dev/null
    [ ! -s "$runs/ds.pid" ] || { kill -TERM -- "-$(cat "$runs/ds.pid")" 2> /dev/null; rm -f "$runs/ds.pid"; }
    say "== 내림 $([ $bad = 0 ] && echo 끝 || echo '실패: 위 줄을 본다')"; exit $bad ;;

  prep)
    [ -f "$WS" ] || { say "PC 작업공간이 없다. 먼저 rehearsal/build_pc.sh"; exit 1; }
    see=$("$HERE/run.sh" check | tee /dev/stderr; exit "${PIPESTATUS[0]}") || { say "== 준비 안 됨: 위 줄을 본다"; exit 1; }
    ! grep -qE '^(onnxruntime_vendor|nav2_rotation_shim_controller) 없음' <<< "$see" || { say "== 준비 안 됨: 로봇에 '없음'인 꾸러미를 먼저 깐다(README의 준비물)"; exit 1; }
    "$HERE/run.sh" deploy || { say "== 준비 안 됨: 위 줄을 본다"; exit 1; }
    say "== 준비 끝. 로봇과 상자를 놓고 run.sh film" ;;

  film)
    TAG=${1:-$(date +%m%d_rl_%H%M%S)}; need_tag; mkdir -p "$runs"; export IN_FILM=" "   # up과 go가 '다음은 이 명령' 안내를 빼게 한다
    [ -t 0 ] || { echo "터미널에서 친다(Enter를 받는다)"; exit 2; }
    exec 8> "$runs/film.lock"; flock -n 8 || { say "film이 이미 돌고 있다"; exit 1; }
    cut=; trap 'cut=1' INT TERM HUP   # 도는 단계가 먼저 받아 멈추고, 끝나면 아래에서 내린다
    ask() {  # Enter면 0, q나 Ctrl+C면 1. 먼저 눌러 둔 글쇠는 버린다: 묻기 전에 친 Enter로 출발하지 않게
      local a s; while read -r -t 0; do read -r -t 0.1 _ || break; done
      printf '\n>>> %s ' "$1"
      while [ -z "$cut" ]; do read -r -t 1 a; s=$?; [ $s -gt 128 ] || { [ $s = 0 ] && [ -z "$a" ]; return; }; done; return 1
    }
    "$HERE/run.sh" up "$TAG" 8>&-; w=$?
    # up은 실패하면 스스로 내린다(끝 코드 1). 다 띄운 뒤 신호로 끊겼으면(128 넘음) 아래에서 내린다
    [ $w = 0 ] || { [ $w -gt 128 ] && [ "$(cat "$runs/tag" 2> /dev/null)" = "$TAG" ]; } || { say "== 촬영 안 함: 위 줄을 본다"; exit 1; }
    rc=5   # 5: 출발하지 않고 그만둠
    while [ -z "$cut" ] && [ $w = 0 ]; do
      if [ "${SKIP_WHERE:-0}" != 1 ]; then
        "$HERE/run.sh" where 8>&-; w=$?; [ -z "$cut" ] || break
        [ $w = 0 ] || { w=0; ask "아직 출발하지 않는다. 고쳐 놓고 Enter를 누르면 다시 본다(그만두려면 q 치고 Enter):" || break; continue; }
      fi
      ask "Enter를 누르면 출발한다. 자리를 한 번 더 보고 3초를 센 뒤 움직인다(그만두려면 q 치고 Enter):" || break
      "$HERE/run.sh" go 8>&-; rc=$?
      [ $rc = 4 ] || break   # 4면 그 사이 자리가 달라진 것이다. 다시 본다
      rc=5
    done
    [ -z "$cut" ] || [ $rc != 5 ] || rc=130
    trap '' INT TERM HUP   # 내리고 기록을 가져오는 동안은 끊지 않는다
    "$HERE/run.sh" down 8>&- || { say "!!! 내리기가 다 안 됐다. run.sh down을 한 번 더 !!!"; [ $rc != 0 ] || rc=1; }
    case $rc in 0) say "== 촬영 끝: 도착. 기록 $out/$TAG" ;; 5) say "== 출발하지 않고 내렸다" ;; 130) say "== Ctrl+C로 멈추고 내렸다" ;; *) say "== 도착하지 못했다(끝 코드 $rc). 위 줄을 본다" ;; esac
    exit $rc ;;

  view) RVIZ_MODE=overview NAV2FLEET_WS_SETUP=$WS exec "$KIT/rviz_pc.sh" "$NS" ;;
  *) sed -n 2,14p "$0"; exit 2 ;;
esac
