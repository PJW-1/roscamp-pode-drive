#!/usr/bin/env bash
# 헤드리스 확인: Gazebo 없이 controller_server 하나를 nav_families.yaml을 덮은 시뮬 Nav2 설정으로 띄워 configure까지 간다.
# configure에서 다섯 controller 플러그인(DWB · A3g 사슬 · RL · RL+shim · RPP)을 만들고 매개변수를 읽는다.
# 사용(WSL): bash headless_check.sh [INSTALL] [LOG_DIR]. LOCALHOST, nice 10.
# 도메인은 HEADLESS_DOMAIN(기본 146). Gazebo 판(run_families.sh)이 88 · 89를, 창 2가 86 · 87을, 창 1이 97 · 143을 쓰므로 겹치지 않게 했다(12-11 첫 확인은 88, 둘째는 87).
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
INSTALL=${1:-$HOME/gg_build/fam4/install}
LOG=${2:-$HOME/gz_runs/nav_families_headless}
mkdir -p "$LOG"
set +u
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source "$INSTALL/setup.bash"
set -u
export ROS_DOMAIN_ID=${HEADLESS_DOMAIN:-146} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 - "$REPO" "$LOG/nav2_sim.yaml" <<'EOF'
import sys
from pathlib import Path
import yaml
from fleet_gz_sim import launch_parts
repo, out = Path(sys.argv[1]), Path(sys.argv[2])
fam = yaml.safe_load((repo / "sim/fleet_gz_sim/nav_overrides/nav_families.yaml").read_text(encoding="utf-8"))
launch_parts.sim_nav_params(repo / "pode/pode_nav_config/params/nav2_params.yaml", out,
                            max_speed=launch_parts.nav_speed_mps(), overrides=fam, auto_mppi=False,
                            avoidance=launch_parts.avoidance_file())
# nav2.launch.py가 로봇마다 채우는 자리. 이 확인은 namespace 없이 띄운다
out.write_text(out.read_text(encoding="utf-8").replace("<robot_namespace>", ""), encoding="utf-8")
print("params", out)
EOF
nice -n 10 ros2 run nav2_controller controller_server --ros-args --params-file "$LOG/nav2_sim.yaml" \
  -p use_sim_time:=false > "$LOG/controller_server.log" 2>&1 &
pid=$!
for i in $(seq 30); do ros2 lifecycle get /controller_server >/dev/null 2>&1 && break; sleep 1; done
echo "before: $(ros2 lifecycle get /controller_server 2>&1)"
timeout 60 ros2 lifecycle set /controller_server configure 2>&1
echo "after: $(ros2 lifecycle get /controller_server 2>&1)"
kill -INT $pid 2>/dev/null; sleep 3; kill -9 $pid 2>/dev/null
echo "--- log: created controllers"
grep -E "Created controller|Created .*critic|Loaded critic|Setting|DWB|ERROR|FATAL|Failed|failed|exception" \
  "$LOG/controller_server.log" | head -60
