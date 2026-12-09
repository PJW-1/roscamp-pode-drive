#!/usr/bin/env bash
# 로봇에서 우리 스택(start.sh가 띄운 real_pode.launch.py · pode_fsm.launch.py 프로세스 그룹)과 bag 녹화를
# pid 파일이 아니라 실제 프로세스 목록(ps)으로 찾는다. 로봇에 두지 않고 PC에서 ssh 표준 입력으로 보낸다:
#   ssh pinky@192.168.0.201 bash -s check < stack_check.sh   # 보기만 한다
#   ssh pinky@192.168.0.201 bash -s stop  < stack_check.sh   # stop.sh · bag_record.sh stop 뒤, pid 파일이 놓친
#                                                            # 우리 launch 그룹과 bag 녹화기도 내리고 다시 본다
# 까닭: stop.sh · 옛 1.4절 확인은 logs/launch.pid만 믿는다. pid 파일이 없거나 옛것이면 launch가 돌아도
# "not running" · "스택 없음"이 나온다(12-09 실행서 결함).
# 우리 그룹 = 명령 줄에 real_pode.launch.py나 pode_fsm.launch.py가 있고 작업 폴더(/proc/PID/cwd)가 이 키트
# 폴더인 프로세스의 그룹(start.sh가 키트 폴더로 cd한 뒤 setsid로 띄워 launch 프로세스가 그룹 우두머리다).
# 우리 bag 녹화 = 작업 폴더가 키트 폴더인 ros2 bag record(bag_record.sh와 같은 확인).
# 그 밖의 ROS 프로세스(팀원 bringup · 녹화, 다른 폴더에서 띄운 launch, launch만 죽고 남은 자식)는 보여 주기만
# 하고 끄지 않는다. pid 파일 그룹이 살아 있는데 우리 launch가 아니면 그 그룹 전체를 그 밖의 것으로 센다.
# 끝 코드: 0 우리 그룹 · bag 녹화 없음, 그 밖의 ROS 프로세스도 없음("스택 없음")
#          1 우리 그룹이나 bag 녹화가 돈다("스택 돎". stop이면 내리지 못했다)
#          3 우리 것은 없는데 그 밖의 ROS 프로세스가 돈다(사람이 목록을 보고 정한다)
#          2 확인하지 못했다(인자 오류, 작업 폴더 없음, ps 실패)
# STACK_CHECK_OTHER_RE: "그 밖의 ROS 프로세스"를 고르는 정규식(시험용으로만 바꾼다)
mode=${1:-check}
case $mode in
  check|stop) ;;
  *) echo "usage: ssh ROBOT bash -s check|stop < stack_check.sh"; exit 2 ;;
esac
cd ~/nav2fleet_real 2> /dev/null || { echo "!!! ~/nav2fleet_real 없음: 확인 못 함"; exit 2; }
here=$(pwd -P)
OURS_RE='real_pode[.]launch[.]py|pode_fsm[.]launch[.]py'
BAG_RE='ros2 bag record'
OTHER_RE=${STACK_CHECK_OTHER_RE:-'ros2 (launch|run)|/opt/ros/|/install/|component_container|nav2fleet_real'}
SNAP=

# ps 한 번으로 본다(좀비 제외, -ww: 명령 줄을 자르지 않는다). 줄: pid pgid etimes args
snap() {
  SNAP=$(ps -ww -eo pid=,pgid=,stat=,etimes=,args= 2> /dev/null | awk '$3 !~ /^Z/ { s = $1 " " $2 " " $4; $1 = $2 = $3 = $4 = ""; sub(/^ +/, ""); print s " " $0 }') \
    || return 1
  [ -n "$SNAP" ]
}
mine() { [ "$(readlink "/proc/$1/cwd" 2> /dev/null)" = "$here" ]; }   # 키트 폴더에서 돈 프로세스인가
our_groups() {
  awk -v re="$OURS_RE" '$0 ~ re { print $1, $2 }' <<< "$SNAP" | while read -r p g; do mine "$p" && echo "$g"; done | sort -un
}
bag_pids() { awk -v re="$BAG_RE" '$0 ~ re { print $1 }' <<< "$SNAP" | while read -r p; do mine "$p" && echo "$p"; done; }
in_groups() { awk -v gs=" $* " 'index(gs, " " $2 " ") > 0' <<< "$SNAP"; }
kitlike() {   # 표준 입력 줄(pid pgid etimes args) 가운데 ROS 프로세스이거나 키트 폴더에서 돈 것이 있는가
  local p g t args
  while read -r p g t args; do
    [[ $args =~ $OTHER_RE ]] && return 0
    mine "$p" && return 0
  done
  return 1
}

report() {
  local groups bags pf stale= others g n lead rest
  groups=$(our_groups | tr '\n' ' '); groups=${groups% }
  bags=$(bag_pids | tr '\n' ' '); bags=${bags% }
  for g in $groups; do
    n=$(in_groups "$g" | wc -l)
    lead=$(awk -v g="$g" '$1 == g { $1 = $2 = $3 = ""; sub(/^ +/, ""); print; exit }' <<< "$SNAP")
    [ -n "$lead" ] || lead="(우두머리 $g는 끝남)"
    echo "우리 스택: 그룹 $g, 프로세스 ${n}개, 우두머리 ${lead:0:150}"
  done
  [ -n "$groups" ] || echo "우리 스택: 그룹 없음"
  pf=$(cat logs/launch.pid 2> /dev/null)
  if [ -z "$pf" ]; then
    echo "pid 파일: 없음"
  elif [[ " $groups " == *" $pf "* ]]; then
    echo "pid 파일: $pf (위 그룹과 같다)"
  elif in_groups "$pf" | kitlike; then
    stale=$pf
    echo "!!! pid 파일: $pf 그룹이 살아 있는데 우리 launch가 아니다(옛 pid 파일이거나 launch만 죽고 자식이 남음). 아래 목록을 본다"
  elif [ -n "$(in_groups "$pf")" ]; then
    echo "pid 파일: $pf (그 번호의 그룹은 ROS · 키트 프로세스가 아니다: 옛 pid 파일)"
  else
    echo "pid 파일: $pf (그 그룹은 없다: 옛 pid 파일)"
  fi
  if [ -n "$bags" ]; then echo "bag 녹화: pid $bags"; else echo "bag 녹화: 없음"; fi
  # 그 밖의 ROS 프로세스: 우리 그룹 · bag 밖, ros2 daemon 제외. 우리 것이 아닌 pid 파일 그룹과, 우리 것이 아닌
  # 같은 launch · bag 녹화(작업 폴더가 다르거나 읽지 못함)는 OTHER_RE와 상관없이 넣는다
  rest=$(awk -v re="$OTHER_RE" -v ours="$OURS_RE|$BAG_RE" -v gs=" $groups " -v bs=" $bags " -v pf="$stale" \
    'index(gs, " " $2 " ") == 0 && index(bs, " " $1 " ") == 0 && ($2 == pf || $0 ~ ours || ($0 ~ re && $0 !~ /_ros2_daemon/))' <<< "$SNAP")
  others=0
  [ -z "$rest" ] || others=$(wc -l <<< "$rest")
  echo "그 밖의 ROS 프로세스: ${others}개"
  [ -z "$rest" ] || awk '{ printf "  pid %s 그룹 %s %s초 전 시작: ", $1, $2, $3; $1 = $2 = $3 = ""; sub(/^ +/, ""); print substr($0, 1, 150) }' <<< "$rest"
  if [ -n "$groups$bags" ]; then echo "판정: 스택 돎"; return 1; fi
  if [ "$others" -gt 0 ]; then echo "판정: 우리 스택 없음, 그 밖의 ROS 프로세스 있음(사람이 보고 정한다)"; return 3; fi
  echo "판정: 스택 없음"; return 0
}

if [ "$mode" = stop ]; then
  # 로봇의 stop.sh는 pid 파일 그룹의 명령 줄만 본다. 그 그룹이 살아 있는데 키트 폴더의 우리 launch가 아니면
  # (pid 번호가 다른 폴더의 같은 launch에 다시 쓰임) stop.sh를 부르지 않는다
  snap || { echo "!!! ps 실패: 확인 못 함"; exit 2; }
  pf=$(cat logs/launch.pid 2> /dev/null)
  if [ -n "$pf" ] && [ -n "$(in_groups "$pf")" ] && ! our_groups | grep -qx -- "$pf"; then
    echo "-- stop.sh 건너뜀: pid 파일 그룹 $pf는 키트 폴더의 우리 launch가 아니다(아래 목록을 본다)"
  else
    echo "-- stop.sh"; ./stop.sh; echo "-- stop.sh 끝 코드 $?"
  fi
  echo "-- bag_record.sh stop"; ./bag_record.sh stop; echo "-- bag_record.sh 끝 코드 $?"
  snap || { echo "!!! ps 실패: 확인 못 함"; exit 2; }
  left=$(our_groups | tr '\n' ' ')
  for g in $left; do
    echo "-- pid 파일이 놓친 우리 그룹 $g에 TERM"
    kill -TERM -- "-$g" 2> /dev/null
  done
  bags=$(bag_pids | tr '\n' ' ')
  for p in $bags; do
    echo "-- 남은 bag 녹화기 $p에 INT(bag을 마무리한다)"
    kill -INT "$p" 2> /dev/null
  done
  if [ -n "$left$bags" ]; then
    for _ in $(seq 40); do
      snap || break
      [ -z "$(our_groups)$(bag_pids)" ] && break
      sleep 0.5
    done
  fi
fi
snap || { echo "!!! ps 실패: 확인 못 함"; exit 2; }
report
