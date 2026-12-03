#!/usr/bin/env bash
# 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓은 뒤 PC에서:  TAG=1204_fw_off1 AMCL=0 up.sh
# 판 bag(FollowWall 상태 포함)과 CPU 기록을 켜고 청소 로봇(CLEANER=1)으로 띄운다. 주행은 하지 않는다.
# AMCL=1이면 amcl 후보(transform_tolerance 0.3, update_min_d 0.05)를 이 판에만 넣는다(CLEANER_AMCL=1)
set -uo pipefail
TAG=${TAG:?TAG가 필요하다}
AMCL=${AMCL:?AMCL이 필요하다(0 끔, 1 켬)}
source "$(dirname "$(readlink -f "$0")")/common.sh"
[[ $AMCL == 0 || $AMCL == 1 ]] || die "bad AMCL: $AMCL"
# 후보 끔 · 켬에 따라 로봇 AMCL이 가져야 할 값(계획서 2절)
if [ "$AMCL" = 1 ]; then want_tol=0.3 want_d=0.05; else want_tol=1.0 want_d=0.15; fi

# ---- 시작 전 확인 ----
rs true || die "로봇 $R에 ssh가 안 된다"
ss -lun | grep -q ':11811 ' || die "PC 디스커버리 서버(11811)가 없다"
rs '[ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null' && die "로봇에서 launch가 이미 돈다(stop.sh 먼저)"
rs "[ ! -e bags/$TAG ]" || die "로봇에 bags/$TAG가 이미 있다. TAG를 바꾼다"
[ ! -e "$out/$TAG" ] || die "PC에 $out/$TAG가 이미 있다. TAG를 바꾼다"
# 로봇 키트가 이 브랜치인가: 보낸 패키지 소스 전부와 키트 스크립트가 PC HEAD와 같아야 한다
pc_sum=$(kit_sum_pc) && [ -n "$pc_sum" ] || die "PC에서 HEAD 목록을 만들지 못했다"
robot_sum=$(kit_sum_robot)
[ "$robot_sum" = "$pc_sum" ] || die "로봇 소스가 PC HEAD $(git -C "$REPO" rev-parse --short HEAD)와 다르다(robot ${robot_sum:-없음}, pc $pc_sum). 이 브랜치로 배포 · 빌드 먼저"
# 빌드는 FollowWall 패키지 설치로만 본다(설치가 소스와 같은지는 deploy 뒤 colcon build로 맞춘다)
rs 'source env.sh > /dev/null 2>&1 && ros2 pkg prefix pode_follow_wall > /dev/null' || die "로봇에 pode_follow_wall이 없다"
pcenv || die "pc_env.sh"
say "== $TAG 올림: $NS CLEANER=1 AMCL=$AMCL (로봇 소스 = PC HEAD $(git -C "$REPO" rev-parse --short HEAD), 목록 md5 $pc_sum)"
say "throttle 시작: $(rs 'vcgencmd get_throttled; vcgencmd measure_temp' | tr '\n' ' ')"
off=$(clock_offset) || die "로봇 시계를 읽지 못했다"
say "시계 차 robot-pc ${off% *} s (왕복 절반 ${off#* } s)"

# ---- 기록 켜기 ----
# 여기부터 실패하면 기록기나 로봇 묶음이 남을 수 있다: 무엇이 남았는지 알리고 down.sh를 가리킨다
die() {
  say "멈춤: $*"
  say "!!! 로봇에 판 bag · CPU 기록 · launch가 남았을 수 있다. TAG=$TAG down.sh로 내린다 !!!"
  exit 1
}
trap 'die "신호로 끊겼다"' INT TERM
rs "rm -f logs/cpu_$TAG.pid" || die "로봇의 옛 pid 파일을 지우지 못했다"
rs "CLEANER=1 ./bag_record.sh start $NS $TAG" 2>&1 | tee -a "$runs/run_$TAG.log"
[ "${PIPESTATUS[0]}" = 0 ] || die "판 bag을 켜지 못했다"
cpu0=$(rs "date +%s.%N; setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_$TAG.csv --interval 1 \
    --match component_container --match pode_fsm > logs/cpu_$TAG.log 2>&1 < /dev/null &
    echo \$! > logs/cpu_$TAG.pid" | head -1) || die "CPU 기록을 켜지 못했다"
say "cpu 기록 시작 robot $cpu0"
sleep 2; rs "kill -0 \$(cat logs/cpu_$TAG.pid)" || die "CPU 기록이 바로 끝났다(logs/cpu_$TAG.log)"

# ---- 띄우기 (청소 로봇, 후보는 AMCL로만 바꾼다) ----
rs "CLEANER=1 CLEANER_AMCL=$AMCL ./start.sh $NS 0.12 0.10 1.5708" 2>&1 | tee -a "$runs/run_$TAG.log"
[ "${PIPESTATUS[0]}" = 0 ] || die "start.sh 실패"
launch=$(rs 'ls -t logs/launch_*.log | head -1')
say "launch 기록 $(basename "$launch")"

# ---- Nav2 active 뒤 IDLE까지 ----
say "Nav2가 뜨기를 기다린다(최대 180 s)"
ok=0; st=
end=$((SECONDS + 180))
while [ $SECONDS -lt $end ]; do
  st=$(timeout 8 ros2 topic echo "/$NS/state" --once --qos-reliability best_effort --field state 2> /dev/null | head -1)
  rs 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && die "launch 로그에 실패 줄이 있다"
  [ "$st" = IDLE ] && { ok=1; break; }
  sleep 5
done
[ $ok = 1 ] || die "180 s 안에 IDLE이 되지 않았다. 마지막 상태: ${st:-없음}"

# ---- 띄운 값이 이 판의 것인가 ----
param() { timeout 20 ros2 param get "/$NS/$1" "$2" 2> /dev/null | sed -n 's/^.* value is: //p'; }
tol=$(param amcl transform_tolerance)
upd=$(param amcl update_min_d)
plugins=$(param controller_server controller_plugins)
say "amcl transform_tolerance $tol, update_min_d $upd, controller_plugins $plugins"
python3 -c "import sys; a, b, c, d = map(float, sys.argv[1:]); sys.exit(not (abs(a - b) < 1e-9 and abs(c - d) < 1e-9))" \
  "${tol:-nan}" "$want_tol" "${upd:-nan}" "$want_d" || die "AMCL 값이 AMCL=$AMCL과 다르다(바라는 값 $want_tol, $want_d)"
[[ $plugins == *FollowWall* ]] || die "controller_server에 FollowWall이 없다"
say "배터리: $(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2>&1 | head -1)"
say "== 올림 끝. 주행 전이다"
