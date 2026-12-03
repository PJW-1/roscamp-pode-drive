#!/usr/bin/env bash
# 가짜 실행: 로봇 없이 up.sh · fleet.sh · board.sh · down.sh를 돌려 보낼 명령만 찍는다.
# ssh · scp · ros2 · ss(board.sh는 python3도)를 대역으로 바꾼다. 대역은 받은 인자를 calls.log에 적고 정해진 답을 낸다.
#   bash fake_run.sh <PC 작업공간 install/setup.bash>     # 결과: 이 폴더의 out/
set -u
D=$(dirname "$(readlink -f "$0")")
S=$(dirname "$D")/scripts
SETUP=${1:?PC 작업공간 setup.bash가 필요하다(fleet.sh의 params 확인용)}
O="$D/out"
rm -rf "$O"; mkdir -p "$O/bin" "$O/ws/install" "$O/base" "$O/rosenv"
log="$O/calls.log"
# 진짜 작업공간을 읽은 뒤에도 대역이 PATH 맨 앞에 오게 한다(ROS setup이 /opt/ros/.../bin을 앞에 넣는다)
printf "source '%s'\nexport PATH=\"\$FAKE_FRONT:\$PATH\"\n" "$SETUP" > "$O/ws/install/setup.bash"
: > "$O/rosenv/setup.bash"
export FAKE_LOG=$log FAKE_AMCL=0

cat > "$O/bin/ssh" <<'EOF'
#!/bin/bash
cmd=${!#}
printf 'ssh %s\n' "$cmd" >> "$FAKE_LOG"
case $cmd in
  *'pgrep -g'*) exit 1 ;;
  *KIT_FILES=*) echo "$FAKE_KITSUM" ;;
  *'grep -q -E "Failed to load'*) exit 1 ;;
  *SOURCE_COMMIT*) echo fakecommit ;;
  *vcgencmd*) echo "throttled=0x0"; echo "temp=50.1'C" ;;
  *'date +%s.%N; setsid'*) date +%s.%N ;;
  *'; date +%s.%N') date +%s.%N ;;
  *'ls -t logs/launch_'*) echo logs/launch_120000.log ;;
  *'./start.sh'*) echo "started (speed 0.12 m/s, group 4242), log /fake/logs/launch_120000.log" ;;
  *'pgrep -af'*) ;;
esac
exit 0
EOF
cat > "$O/bin/scp" <<'EOF'
#!/bin/bash
printf 'scp %s\n' "$*" >> "$FAKE_LOG"
src=${@: -2:1}; dst=${!#}
if [ "$1" = -q ] && [ "$2" = -r ]; then
  mkdir -p "$dst/$(basename "$src")" && echo done > "$dst/$(basename "$src")/metadata.yaml"
else
  echo "[WARN] fake: Lookup would require extrapolation into the future" > "$dst/$(basename "$src")"
fi
EOF
cat > "$O/bin/ros2" <<'EOF'
#!/bin/bash
printf 'ros2 %s\n' "$*" >> "$FAKE_LOG"
case "$*" in
  *'param get /pode2/amcl transform_tolerance'*)
    [ "$FAKE_AMCL" = 1 ] && echo "Double value is: 0.3" || echo "Double value is: 1.0" ;;
  *'param get /pode2/amcl update_min_d'*)
    [ "$FAKE_AMCL" = 1 ] && echo "Double value is: 0.05" || echo "Double value is: 0.15" ;;
  *'controller_plugins'*)
    echo "String array value is: ['FollowPath', 'FollowPathThrough', 'FollowPathReverse', 'FollowPathGoal', 'FollowWall']" ;;
  *'/pode2/state'*) echo IDLE ;;
  *battery*) echo 90.0 ;;
  'topic info /central/orders'*) echo "Publisher count: 1" ;;
  *'--field run_mode'*) echo STOP ;;
esac
exit 0
EOF
cat > "$O/bin/ss" <<'EOF'
#!/bin/bash
echo "UNCONN 0 0 0.0.0.0:11811 0.0.0.0:*"
EOF
chmod +x "$O/bin/"*
# 저장소 맨 위(이 폴더에서 네 단계 위). WSL에서 Windows 작업 폴더의 git을 못 읽는 경우를 위해 직접 준다
export REPO=${REPO:-$(cd "$D/../../../.." && pwd)}
export FAKE_FRONT="$O/bin"
export PATH="$O/bin:$PATH" FW_BASE="$O/base" WS="$O/ws" ROS_SETUP="$O/rosenv/setup.bash"

run() {  # 이름, 명령...
  local name=$1
  echo "==== $name" | tee -a "$log"
  shift
  "$@" > "$O/$name.out" 2>&1
  echo "exit $?" | tee -a "$log"
}
# 로봇 소스 목록 값: 대역은 PC HEAD로 만든 값을 그대로 낸다(git이 읽히는 작업 폴더에서 돌린다)
FAKE_KITSUM=$(TAG=x bash -c 'source "$1/common.sh" && kit_sum_pc' _ "$S") || { echo "kit_sum_pc 실패"; exit 1; }
export FAKE_KITSUM
echo "PC HEAD 목록 md5 $FAKE_KITSUM" | tee -a "$log"
TAG=1204_dry_off1 AMCL=0 run up_off bash "$S/up.sh"
TAG=1204_dry_off1 run fleet_off bash "$S/fleet.sh"
TAG=1204_dry_off1 run down_off bash "$S/down.sh"
FAKE_AMCL=1 TAG=1204_dry_on1 AMCL=1 run up_on bash "$S/up.sh"
# 로봇 AMCL 값이 후보와 다르면 멈춰야 한다(대역은 끔 값을 낸다)
FAKE_AMCL=0 TAG=1204_dry_bad AMCL=1 run up_mismatch bash "$S/up.sh"
TAG=1204_dry_x AMCL=2 run up_bad_amcl bash "$S/up.sh"
# 로봇 소스가 HEAD와 다르면 아무것도 켜지 않고 멈춰야 한다
FAKE_KITSUM=0123 TAG=1204_dry_old AMCL=0 run up_old_kit bash "$S/up.sh"
# board.sh: python3도 대역으로(진짜 노드를 띄우지 않게)
mkdir -p "$O/bin_board"
printf '#!/bin/bash\nprintf "python3 %%s\\n" "$*" >> "$FAKE_LOG"\n' > "$O/bin_board/python3"
chmod +x "$O/bin_board/python3"
FAKE_FRONT="$O/bin_board:$O/bin" PATH="$O/bin_board:$PATH" run board bash "$S/board.sh"
