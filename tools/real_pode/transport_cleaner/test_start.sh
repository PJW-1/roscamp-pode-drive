#!/usr/bin/env bash
# 로봇 start.sh의 새 스위치 시험: PERSON_TURN · LOC_WATCH · PASS_MARGIN_M이 launch 인자가 되는지, 틀린 값은 띄우기 전에 멈추는지.
# start.sh · env.sh · net.sh · lidar_free.sh는 진짜, ros2와 make_params.py는 가짜다. 로봇에 닿지 않는다.
#   bash tools/real_pode/transport_cleaner/test_start.sh
set -u
here=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
root=$(mktemp -d); trap 'rm -rf -- "$root"' EXIT
mkdir -p "$root/bin" "$root/home/pinky_pro/install" "$root/home/nav2fleet_ws/install" "$root/ros/share/vision_msgs"
touch "$root/home/pinky_pro/install/local_setup.bash" "$root/home/nav2fleet_ws/install/local_setup.bash"
echo 'export ROS_STUB=1' > "$root/ros_setup.bash"
printf '#!/bin/bash\nprintf "%%s\\n" "$@" > "%s/args"\n' "$root" > "$root/bin/ros2"; chmod +x "$root/bin/ros2"
fails=0
check() { if [ "$2" = 0 ]; then echo "통과: $1"; else echo "실패: $1"; fails=$((fails + 1)); fi; }
go() {  # 이름=값 ... : 가짜 묶음에서 진짜 start.sh를 돌린다. 결과는 rc · out · args
  rm -rf "${root:?}/kit" "$root/args"; mkdir -p "$root/kit"
  cp "$here"/{start,env,net,lidar_free}.sh "$root/kit"; echo "print('params ok')" > "$root/kit/make_params.py"
  # 트레이 기둥 지우기는 기본이 켬이라 그 패키지가 깔려 있어야 뜬다: 여기서는 끈다
  env -i PATH="$root/bin:/usr/bin:/bin" HOME="$root/home" ROS_SETUP="$root/ros_setup.bash" AMENT_PREFIX_PATH="$root/ros" TRAY_FILTER=0 \
    "$@" timeout 30 bash "$root/kit/start.sh" pode3 0.64 0.10 1.5708 > "$root/out" 2>&1; rc=$?
  for _ in $(seq 30); do [ "$rc" != 0 ] || [ -s "$root/args" ] && break; sleep 0.1; done
}
has() { grep -qxF "$1" "$root/args" 2>/dev/null; }
new() { grep -cE '^(person_dodge_turn_room|loc_watch|peer_pass_margin_m):=' "$root/args" 2>/dev/null; }
refused() { [ "$rc" = 2 ] && [ ! -e "$root/args" ] && grep -q "$1" "$root/out"; }
D="VISION_LINK=1 PERSON_DODGE=1"
# 키트(robots.sh)가 청소 로봇에게 실제로 넘기는 값. CLEANER=1(FollowWall)은 넘기지 않는다
C="PLAN_KEEP=0 DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3"

go A=1; check "안 주면 새 인자가 없다(rc $rc)" "$([ $rc = 0 ] && [ "$(new)" = 0 ] && echo 0 || echo 1)"
go PERSON_TURN=0 LOC_WATCH=0 PASS_MARGIN_M=0; check "0이면 새 인자가 없다(rc $rc)" "$([ $rc = 0 ] && [ "$(new)" = 0 ] && echo 0 || echo 1)"
# shellcheck disable=SC2086
{
go $D PERSON_TURN=1; check "PERSON_TURN=1 -> person_dodge_turn_room:=true(rc $rc)" "$(has person_dodge_turn_room:=true && [ "$(new)" = 1 ] && echo 0 || echo 1)"
go VISION_LINK=1 PERSON_TURN=1; check "거절: PERSON_DODGE 없는 PERSON_TURN=1(rc $rc)" "$(refused 'PERSON_TURN=1 needs PERSON_DODGE=1' && echo 0 || echo 1)"
go $D PERSON_TURN=yes; check "거절: PERSON_TURN=yes(rc $rc)" "$(refused 'bad PERSON_TURN' && echo 0 || echo 1)"
go LOC_WATCH=1; check "LOC_WATCH=1 -> loc_watch:=true(rc $rc)" "$(has loc_watch:=true && [ "$(new)" = 1 ] && echo 0 || echo 1)"
go $C LOC_WATCH=1; check "청소 로봇도 LOC_WATCH를 받는다(rc $rc)" "$(has loc_watch:=true && echo 0 || echo 1)"
go LOC_WATCH=on; check "거절: LOC_WATCH=on(rc $rc)" "$(refused 'bad LOC_WATCH' && echo 0 || echo 1)"
go $C PASS_MARGIN_M=0.04; check "PASS_MARGIN_M=0.04 -> peer_pass_margin_m:=0.04(rc $rc)" "$(has peer_pass_margin_m:=0.04 && [ "$(new)" = 1 ] && echo 0 || echo 1)"
go CLEANER=1 PEER_ROBOTS=pode1,pode2,pode3 PASS_MARGIN_M=0.04; check "FollowWall 청소 로봇도 PASS_MARGIN_M을 받는다(rc $rc)" "$(has peer_pass_margin_m:=0.04 && echo 0 || echo 1)"
go PASS_MARGIN_M=0.04; check "거절: PEER_ROBOTS 없는 PASS_MARGIN_M(rc $rc)" "$(refused 'PASS_MARGIN_M needs PEER_ROBOTS' && echo 0 || echo 1)"
for bad in 4 0.11 -0.01 0.04m .04; do go $C PASS_MARGIN_M=$bad; check "거절: PASS_MARGIN_M=$bad(rc $rc)" "$(refused 'bad PASS_MARGIN_M' && echo 0 || echo 1)"; done
for v in PERSON_TURN=1 LOC_WATCH=1 PASS_MARGIN_M=0.04; do go NO_MOTION=1 $v; check "거절: NO_MOTION=1과 $v(rc $rc)" "$(refused "NO_MOTION=1 does not take ${v%=*}" && echo 0 || echo 1)"; done
}
echo "실패 $fails"
exit $((fails > 0))
