#!/usr/bin/env bash
# PC에서 저장소의 커밋된 HEAD를 로봇에 복사한다:  tools/real_pode/deploy.sh pinky@192.168.2.201
# 패키지 -> ROBOT:~/nav2fleet_ws/src/<저장소 경로>/, 실행 묶음(지도 포함) -> ROBOT:~/nav2fleet_real/
# 로봇을 다른 사람과 같이 쓰면 주소 뒤에 폴더를 붙인다: deploy.sh pinky@192.168.2.11:ifp_1217 -> ROBOT:~/ifp_1217/nav2fleet_{ws,real}/
#   그 로봇에 ~/ifp_*가 있는데 폴더를 안 붙이면 거절한다(홈에 깔려면 INTO_HOME=1)
# 빌드와 실행은 하지 않는다. 지우기는 각 패키지 폴더 안에서만 한다(logs, params는 남는다).
# RL controller도 보내려면 WITH_RL=1 deploy.sh ROBOT_HOST: 로봇의 onnxruntime_vendor와 RotationShim을 먼저 확인하고,
# pode_rl_controller와 시뮬 RL 설정 파일을 보낸 뒤 그 패키지만 로봇에서 빌드한다.
set -euo pipefail
[ $# -eq 1 ] || { echo "usage: deploy.sh ROBOT_HOST[:FOLDER]"; exit 2; }
host=${1%%:*} dir=
if [[ $1 == *:* ]]; then
  dir=${1#*:}
  [[ $dir =~ ^[A-Za-z0-9_][A-Za-z0-9_.-]*$ ]] || { echo "bad folder: '$dir' (로봇 홈 바로 아래 폴더 이름 하나)"; exit 2; }
fi
base="~${dir:+/$dir}"
repo=$(git -C "$(dirname "$(readlink -f "$0")")" rev-parse --show-toplevel)
packages=(interfaces/fleet_interfaces pode/pode_fsm pode/pode_nav_config
  pode/pode_avoidance pode/pode_peer_obstacles pode/pode_scan_filter pode/pode_dock
  pode/pode_plan_keep pode/pode_timing_shim pode/pode_delay_comp pode/pode_turn_band
  pode/pode_aisle_first pode/pode_pose_relay pode/pode_cmd_watchdog
  pode/pode_rpp_center pode/pode_gyro_fix
  pode/pode_scan_deskew pode/pode_touch_guard)
kit=tools/real_pode
# WITH_RL은 1이면 켜고, 비었거나 0이면 끈다. 그 밖의 값은 거절한다
with_rl=${WITH_RL:-0}
case $with_rl in
  0) with_rl= ;;
  1) ;;
  *) echo "bad WITH_RL: use 1 (or unset/0)"; exit 2 ;;
esac
rl_pkg=pode/pode_rl_controller
rl_yaml=sim/fleet_gz_sim/nav_overrides/follow_path_rl.yaml

# ---- RL(선택): 로봇을 바꾸기 전에 onnxruntime_vendor를 확인한다 ----
if [ -n "$with_rl" ]; then
  ort=0
  ssh "$host" 'source /opt/ros/jazzy/setup.bash && ros2 pkg prefix onnxruntime_vendor' > /dev/null || ort=$?
  if [ "$ort" -eq 255 ]; then
    echo "ssh $host failed; nothing copied"; exit 1
  elif [ "$ort" -ne 0 ]; then
    echo "로봇에 onnxruntime_vendor가 없다. 아무것도 복사하지 않았다. 로봇에서 설치한 뒤 다시 한다:"
    echo "  sudo apt update && sudo apt install ros-jazzy-onnxruntime-vendor"
    echo "로봇에 인터넷이 없으면 PC에서 arm64 .deb를 받아 옮긴다:"
    echo "  wget http://packages.ros.org/ros2/ubuntu/pool/main/r/ros-jazzy-onnxruntime-vendor/ros-jazzy-onnxruntime-vendor_0.1.1-1noble.20261026.232151_arm64.deb"
    echo "  sha256sum 값 62c7c56c47f898c58f9f40698268259c6ab322d7fa91ecf2fe960c6967ed2906 확인 뒤 scp, 로봇에서 sudo apt install ./<deb>"
    echo "확인: source /opt/ros/jazzy/setup.bash && ros2 pkg prefix onnxruntime_vendor"
    exit 1
  fi
  # FollowPathRL은 RotationShim으로 감싸므로 shim이 없으면 controller_server가 설정에 실패한다
  shim=0
  ssh "$host" 'source /opt/ros/jazzy/setup.bash && ros2 pkg prefix nav2_rotation_shim_controller' > /dev/null || shim=$?
  if [ "$shim" -ne 0 ]; then
    echo "로봇에 nav2_rotation_shim_controller가 없다(또는 ssh 실패). 아무것도 복사하지 않았다:"
    echo "  sudo apt install ros-jazzy-nav2-rotation-shim-controller"
    exit 1
  fi
fi

# ---- 커밋된 내용만 꺼낸다 ----
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
git -C "$repo" archive HEAD "${packages[@]}" "$kit" | tar -x -C "$tmp"
if [ -n "$(git -C "$repo" status --porcelain -- "${packages[@]}" "$kit")" ]; then
  echo "주의: 커밋하지 않은 변경은 복사하지 않는다(HEAD만 간다)"
fi
if [ -n "$with_rl" ]; then
  git -C "$repo" archive HEAD "$rl_pkg" "$rl_yaml" | tar -x -C "$tmp"
  if [ -n "$(git -C "$repo" status --porcelain -- "$rl_pkg" "$rl_yaml")" ]; then
    echo "주의: RL 쪽도 커밋하지 않은 변경은 복사하지 않는다(HEAD만 간다)"
  fi
fi
echo "HEAD $(git -C "$repo" rev-parse --short HEAD) -> $host"

# ---- 복사 ----
if [ -z "$dir" ] && [ "${INTO_HOME:-}" != 1 ]; then
  own=$(ssh "$host" 'cd ~ && for d in ifp_*/nav2fleet_real; do [ -d "$d" ] && echo "${d%%/*}"; done; true')
  [ -z "$own" ] || { echo "이 로봇에는 우리 폴더가 따로 있다($(echo $own)). 홈에는 다른 사람 작업이 있을 수 있어 복사하지 않았다:" \
    "deploy.sh $host:<폴더> 로 부른다(홈에 깔려면 INTO_HOME=1)"; exit 1; }
fi
ssh "$host" "mkdir -p $base/nav2fleet_ws/src/interfaces $base/nav2fleet_ws/src/pode $base/nav2fleet_real"
# 폴더를 홈처럼 쓰므로(HOME을 바꿔 부른다) 제조사 작업 공간과 파이썬 꾸러미는 진짜 홈 것을 가리키게 한다
[ -z "$dir" ] || ssh "$host" "cd $base && for l in pinky_pro .local; do [ -e \$l ] || [ ! -e ../\$l ] || ln -s ../\$l \$l; done"
# 시각은 옮기지 않고 내용으로 비교한다: 바뀐 파일만 지금 시각이 돼 옛 커밋으로 되돌려도 다시 빌드된다
for pkg in "${packages[@]}"; do
  rsync -a --no-times --checksum --delete "$tmp/$pkg/" "$host:$base/nav2fleet_ws/src/$pkg/"
done
rsync -a "$tmp/$kit/" "$host:$base/nav2fleet_real/"

# ---- RL(선택): 패키지와 설정 파일을 보내고 그 패키지만 빌드한다 ----
if [ -n "$with_rl" ]; then
  ssh "$host" "mkdir -p $base/nav2fleet_ws/src/$(dirname "$rl_yaml")"
  rsync -a --no-times --checksum --delete "$tmp/$rl_pkg/" "$host:$base/nav2fleet_ws/src/$rl_pkg/"
  rsync -a --no-times --checksum "$tmp/$rl_yaml" "$host:$base/nav2fleet_ws/src/$rl_yaml"
  echo "RL: 로봇에서 pode_rl_controller만 빌드한다(gtest 없이, -j1)"
  ssh "$host" "cd $base/nav2fleet_ws && source /opt/ros/jazzy/setup.bash && MAKEFLAGS=-j1 colcon build --packages-select pode_rl_controller --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF"
  echo "RL: 시작은 로봇에서 RL_POLICY=<정책 이름> $base/nav2fleet_real/start.sh ..."
fi

# pode_turn_band(NAV_CTL=tb)는 따로 빌드한다: 그것이 실패해도 나머지 패키지와 NAV_CTL=a3g는 그대로다(사용자 12-13 15:40)
# pode_touch_guard(AGENT_TOUCH=1)도 따로 빌드한다. pode_nav_config가 의존으로 적으므로 1에서는 --packages-ignore로 뺀다
# (--packages-skip이면 pode_nav_config 빌드가 그 설치를 찾다 멈춘다)
echo "복사 끝. 로봇에서 나눠 빌드한다(1이 나머지 전부, 2가 NAV_CTL=tb용, 3이 AGENT_TOUCH=1용. 2 · 3이 실패해도 1과 NAV_CTL=a3g는 그대로):"
echo "  1) cd $base/nav2fleet_ws && colcon build --packages-skip pode_turn_band --packages-ignore pode_touch_guard"
echo "  2) cd $base/nav2fleet_ws && MAKEFLAGS=-j1 colcon build --packages-select pode_turn_band --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF"
echo "  3) cd $base/nav2fleet_ws && MAKEFLAGS=-j1 colcon build --packages-select pode_touch_guard --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF"
