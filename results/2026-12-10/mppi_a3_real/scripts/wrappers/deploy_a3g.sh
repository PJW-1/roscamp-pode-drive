#!/usr/bin/env bash
# 실행서 1.1 · 1.2 · 7.5.1 그대로
PD=/home/ane/ros2camp/podedrive_ws/src/roscamp-pode-drive   # 학원 PC의 pode-drive 체크아웃
WT=/home/ane/ros2camp/wt
P1=pinky@192.168.0.200; P2=pinky@192.168.0.201; P3=pinky@192.168.0.202
RB=$WT/rw-runbook-1210   # 이 실행서 브랜치: stack_check.sh, start_judge.py, kit_check.sh, robot_cpu_trim.sh
OUT=$HOME/real_1210; mkdir -p $OUT   # 오늘 기록과 가져온 launch 기록
SUPER=1 source $WT/rw-main/tools/real_pode/pc_env.sh
declare -A SSH=([pode1]=$P1 [pode2]=$P2 [pode3]=$P3)
declare -A SLOT=([pode2]=P-1 [pode1]=P-2 [pode3]=P-3)
declare -A XY=([P-1]="0.12 0.10" [P-2]="0.38 0.10" [P-3]="0.64 0.10")
declare -A LOG=()   # 로봇마다 이번 launch 기록 경로(pode_start가 채운다)

# 스택 보기 · 내리기: pid 파일이 아니라 ps로 찾는다(0.1절 1번). 끝 코드 0 스택 없음, 1 돎, 3 그 밖의 ROS 프로세스만 있음, 그 밖은 확인 못 함
pode_ps()   { timeout -k 2 20 ssh -o ConnectTimeout=5 "$1" bash -s check < $RB/tools/real_pode/stack_check.sh; }
# pode_down: stop.sh · bag_record.sh stop 뒤 확인. 우리 그룹이 남았다고 나오면(끝 코드 1, 또는 끝 코드 3에 pid 파일 그룹이 살아 있음) 신호는 더 보내지
# 않고 3 s마다 다시 본다. 다시 보는 조회는 남은 시간 안에서만 기다리므로 모두 30 s(+ 끊기 2 s) 안에 끝난다. 그래도 남으면 그 끝 코드로 실패한다
pode_down() {
  local f rc t0 left n=0; f=$(mktemp) || return 2
  timeout -k 5 90 ssh -o ConnectTimeout=5 "$1" bash -s stop < $RB/tools/real_pode/stack_check.sh | tee "$f"; rc=${PIPESTATUS[0]}; t0=$SECONDS
  while [ $rc = 1 ] || { [ $rc = 3 ] && grep -q '그룹이 살아 있는데' "$f"; }; do
    sleep 3; left=$((30 - (SECONDS - t0))); [ $left -ge 1 ] || break
    timeout -k 2 $left ssh -o ConnectTimeout=5 "$1" bash -s check < $RB/tools/real_pode/stack_check.sh > "$f"; rc=$?; n=$((n + 1))
    echo "-- 우리 그룹이 남아 다시 봄 $n ($((SECONDS - t0)) s): $(tail -1 "$f")"
  done
  [ $rc = 0 ] || [ $n = 0 ] || cat "$f"
  rm -f "$f"; return $rc
}
down_all()  { local r rc=0; for r in "$@"; do echo "-- $r"; pode_down ${SSH[$r]} || rc=1; done; return $rc; }

pode_state() { timeout -k 2 15 ros2 topic echo /$1/state --qos-reliability best_effort --once --timeout 10 2> /dev/null | sed -n 's/^state: *//p'; }
# pode_wait_idle <로봇> [제한 s, 기본 IDLE_S 또는 60]: 제한 시간까지 2 s 간격으로 본다. 걸린 시간을 찍고, IDLE이 아니면 끝 코드 1
# (조회 한 번이 응답 없이 최대 15 s 걸리므로 마지막 조회가 제한을 그만큼 넘길 수 있다)
pode_wait_idle() {
  local t0=$SECONDS lim=${2:-${IDLE_S:-60}} s
  while [ $((SECONDS - t0)) -lt $lim ]; do
    s=$(pode_state $1); echo "$1 state=${s:-응답 없음} ($((SECONDS - t0)) s)"; [ "$s" = IDLE ] && return 0; sleep 2
  done
  echo "!!! $1 이 ${lim} s 안에 IDLE이 되지 않았다($((SECONDS - t0)) s). 다음 로봇을 켜지 않는다"; return 1
}
# batt_ok <로봇>: 배터리 %를 찍고, 50 % 밑이거나 읽지 못하면 끝 코드 1(스택이 떠 있을 때만 읽힌다)
batt_ok() {
  local v; v=$(timeout -k 2 15 ros2 topic echo /$1/battery/percent --once --timeout 10 2> /dev/null | sed -n 's/^data: *//p' | head -1)
  echo "$1 battery=${v:-못 읽음} %"
  [ -n "$v" ] && awk -v v="$v" 'BEGIN { exit !(v >= 50) }'
}

# pode_start <로봇> <x> <y>: 스택이 없을 때만(pode_ps 끝 코드 0) 북쪽 방향으로 띄우고 start.sh가 알려 준 기록 경로를 LOG에 둔다
pode_start() {
  local r=$1 out c
  pode_ps ${SSH[$r]} > $OUT/ps_before_$r.txt; c=$?
  [ $c = 0 ] || { cat $OUT/ps_before_$r.txt; echo "!!! $r: 띄우지 않는다(pode_ps 끝 코드 $c)"; return 1; }
  out=$(timeout -k 5 60 ssh -o ConnectTimeout=5 ${SSH[$r]} "cd ~/nav2fleet_real && ./start.sh $r $2 $3 1.5708") || { echo "$out"; echo "!!! $r start.sh 실패"; return 1; }
  echo "$out"
  LOG[$r]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
  [ -n "${LOG[$r]}" ] || { echo "!!! $r: start.sh 출력에 기록 경로가 없다"; return 1; }
}

# pode_judge <로봇> <이름> <몸이 선 자리> [--swap]: 이번 launch 기록을 가져와 판정하고 결과를 $OUT/judge.log에 더한다
pode_judge() {
  local r=$1 tag=$2 slot=$3; shift 3
  [ -n "${LOG[$r]:-}" ] || { echo "!!! $r: launch 기록 경로를 모른다"; return 2; }
  timeout -k 2 60 scp -q ${SSH[$r]}:"${LOG[$r]}" $OUT/${tag}_$r.log || { echo "!!! $r 기록을 가져오지 못했다"; return 2; }
  python3 $RB/tools/real_pode/start_judge.py $OUT/${tag}_$r.log --ns $r --slot $slot "$@" | tee -a $OUT/judge.log
  return ${PIPESTATUS[0]}
}

# judge.log에는 시도마다 "== START <이름> ..." 줄과, 로봇마다 "== CELL <이름> <로봇> IDLE=<끝 코드> JUDGE=<끝 코드>" 줄을 남긴다.
# 한 칸의 합격 = 그 이름의 마지막 START 뒤에 IDLE=0 JUDGE=0인 CELL 줄(3.1절: G12 · G11 합격과 상태 IDLE)
# jlog: judge.log에 한 줄 더하고 화면에도 찍는다. 쓰지 못하면(디스크 참 등) 끝 코드 1이고 시도를 멈춘다
jlog() { echo "$*" | tee -a $OUT/judge.log; [ ${PIPESTATUS[1]} = 0 ] || { echo "!!! judge.log에 쓰지 못했다. 시도를 멈춘다"; return 1; }; }

# round5 <회차> <로봇...>: 5단계 한 회차(3.2 · 3.3절). 적은 순서대로 한 대씩 띄우고(앞 로봇 IDLE 뒤 다음) 기록을 판정한다.
# 하나라도 합격이 아니면 그 자리에서 서고 뒤 로봇은 켜지 않는다. 켠 로봇은 그대로 둔다(출력을 보고 3.1절 규칙대로 정한 뒤 down_all)
round5() {
  local n=$1 r s w j; shift
  jlog "== START s5_n$n $(date +%H:%M:%S) 로봇 $*" || return 1
  for r in "$@"; do
    s=${SLOT[$r]}
    pode_start $r ${XY[$s]} || { jlog "== CELL s5_n$n $r START=실패"; return 1; }
    pode_wait_idle $r; w=$?
    pode_judge $r s5_n$n $s; j=$?
    jlog "== CELL s5_n$n $r IDLE=$w JUDGE=$j" || return 1
    [ $w = 0 ] && [ $j = 0 ] || { echo "!!! 회차 $n $r: IDLE 끝 코드 $w, 판정 끝 코드 $j. 뒤 로봇은 켜지 않았다" | tee -a $OUT/judge.log; return 1; }
  done
  echo "== 회차 $n 끝: 모두 합격" | tee -a $OUT/judge.log
}

# judge_sum <이름 앞머리> <번호...> -- <로봇...>: 번호 × 로봇마다, 그 이름의 마지막 시도(START)에서 나온 CELL 줄을 보인다.
# 칸이 없거나(시도가 그 로봇 전에 섬) IDLE=0 JUDGE=0이 아니면 끝 코드 1. 앞선 시도의 합격은 세지 않는다
judge_sum() {
  local pre=$1 n r line rc=0 nums=() robots=(); shift
  while [ $# -gt 0 ] && [ "$1" != -- ]; do nums+=("$1"); shift; done; shift; robots=("$@")
  for n in "${nums[@]}"; do for r in "${robots[@]}"; do
    line=$(awk -v t="$pre$n" -v r="$r" '$1 == "==" && $2 == "START" && $3 == t { c = "" }
      $1 == "==" && $2 == "START" && $3 == t { st = 1 }
      st && $1 == "==" && $2 == "CELL" && $3 == t && $4 == r { c = $0 } END { print c }' $OUT/judge.log 2> /dev/null)
    echo "$pre$n $r: ${line:-없음}"
    [[ $line == *" IDLE=0 JUDGE=0" ]] || rc=1
  done; done
  [ $rc = 0 ] && echo "모두 합격" || echo "!!! 빠졌거나 합격이 아닌 칸이 있다"
  return $rc
}
set -o pipefail
A3=$WT/mppi-a3-real-1210; V=g   # A3g 거르기 판
A3C=$(git -C $A3 rev-parse --short=8 HEAD); echo "배포할 커밋 $A3C, MPPI 블록 $V"
ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT'   # 배포 전 표식: 지금은 c9defb04(적어 둔다)
{ pode_down $P2 \
  && [ -z "$(git -C $A3 status --porcelain --untracked-files=no)" ] \
  && $A3/tools/real_pode/deploy.sh $P2 \
  && ssh $P2 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
  && ssh $P2 "echo $A3C > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && $RB/tools/real_pode/kit_check.sh $P2 $A3; } || echo "멈춤: pode2 배포 · 빌드 · 확인 중 한 단계가 실패했다(pode2는 main도 이 키트도 아닐 수 있다. 7.5.5로 되돌린다)"
ssh $P2 'source ~/nav2fleet_real/env.sh > /dev/null 2>&1 && ros2 pkg prefix pode_delay_comp && S=$(ros2 pkg prefix pode_nav_config)/share/pode_nav_config/params && ls $S/mppi_a3.yaml $S/lattice/diff_r005_res0025.json && grep -c "FollowPathMPPI_G_settle_A3_e" $S/mppi_a3.yaml && grep -c "MPPI_A3\|PLANNER" ~/nav2fleet_real/start.sh && grep -c plan_keep/decision $(ros2 pkg prefix pode_plan_keep)/lib/python3*/site-packages/pode_plan_keep/node.py'
