#!/usr/bin/env bash
# 비교 판에 쓸 작은 덧빌드: 이미 있는 빌드(WS) 위에 이 저장소의 파이썬 · 설정 패키지와, WS에 없는 a3g의 껍데기 둘
# (pode_timing_shim · pode_delay_comp)을 얹는다. 다른 C++ 컨트롤러는 WS의 것.
# 사용(WSL): build.sh <OVL 폴더>. 무거운 작업 잠금을 쥔다.
set -o pipefail
REPO=$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd); OVL=${1:?overlay dir}; CAMP=/mnt/c/Users/pjw/ros2camp
WS=${PP_WS:-$HOME/gg_build/isaac_escape_052ad4777/src}
[ -e "$OVL" ] && { echo "$OVL exists, give a new folder"; exit 2; }
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
exec 8>>"$CAMP/.heavy_run.lock" 9>>"$CAMP/.heavy_run.lock2"
flock -n 8 && flock -n 9 || { echo "another heavy run holds a lock"; exit 3; }
mkdir -p "$OVL/src"
cp -r "$REPO"/pc/fleet_core "$REPO"/pode/{pode_fsm,pode_nav_config,pode_avoidance,pode_timing_shim,pode_delay_comp} "$REPO"/sim/fleet_gz_sim "$OVL/src/" || exit 1
( cd "$OVL/src" && find . -type f -not -path '*/__pycache__/*' -print0 | sort -z | xargs -0 sha256sum ) > "$OVL/source.sha256"
cd "$OVL" && nice -n 10 colcon build --packages-select fleet_core pode_fsm pode_nav_config pode_avoidance fleet_gz_sim pode_timing_shim pode_delay_comp \
  --allow-overriding fleet_core pode_fsm pode_nav_config pode_avoidance fleet_gz_sim --cmake-args -DBUILD_TESTING=OFF 8>&- 9>&-
