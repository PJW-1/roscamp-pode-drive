#!/usr/bin/env bash
# A3h 판(기준 docs/mppi_a3h_criteria_2026-12-11.md 5절)을 집 PC WSL에서 돈다. 12-11에는 만들기만 했고 돌리지 않았다.
#   bash run_a3h.sh build   # 이 worktree를 ~/gg_build/a3h에 colcon build(무거운 작업 칸 둘 가운데 빈 칸 안에서, ~/ros2camp/heavy_slot.sh)
#   bash run_a3h.sh check   # 설치본 · 덮어쓰기 확인(check_setup.py), 칸 목록과 명령(v2_chain.sh --dry). Gazebo 없음
#   bash run_a3h.sh run     # check가 통과하면 칸 여덟 개를 사슬로 돈다(무거운 작업 잠금을 차례대로 기다려 쥠)
#   bash run_a3h.sh judge   # 판정 표(a3h_judge.py, bag을 읽어 지나침까지)
# 돌리기 전 조건(5절): 좁은 틈 costmap이 개인 main에 들어갔고 이 브랜치에 그 main을 합쳤다(check가 설치본으로 확인),
# 무거운 작업 잠금 순서에서 이 일 차례다. A3H_COMMIT은 Windows git으로 구해 넘긴다(WSL git은 이 worktree를 못 읽는다):
#   A3H_COMMIT=$(git -C C:/Users/pjw/ros2camp/wt/a3h-1211 rev-parse --short HEAD)   # Git Bash에서
# 환경 변수(괄호는 기본): A3H_BUILD(~/gg_build/a3h) A3H_ROOT(~/gz_runs/mppi_a3h_2026-12-11) A3H_DOMAIN(84)
#   A3H_SLOT(1): 무거운 작업 칸. 1 = ~/ros2camp/.heavy_run.lock, 2 = .heavy_run.lock2.
#   TWO_SLOT(0): 1이면 다른 칸의 Gazebo를 기다리지 않는다. 12-11 19:58에 두 번째 칸을 Gazebo에 쓰지 않기로 해 기본은 0(기준 8절)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
A3H_BUILD=${A3H_BUILD:-$HOME/gg_build/a3h}
A3H_ROOT=${A3H_ROOT:-$HOME/gz_runs/mppi_a3h_2026-12-11}
A3H_DOMAIN=${A3H_DOMAIN:-84}
A3H_COMMIT=${A3H_COMMIT:-unknown}
A3H_SLOT=${A3H_SLOT:-1}
case $A3H_SLOT in 1) LOCK_A=$HOME/ros2camp/.heavy_run.lock ;; 2) LOCK_A=$HOME/ros2camp/.heavy_run.lock2 ;; *) echo "A3H_SLOT must be 1 or 2"; exit 2 ;; esac
PLAN=$REPO/results/2026-12-11/mppi_a3h/plan_a3h.txt
unset GIT_DIR GIT_WORK_TREE
env_on() { set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; [ -f "$A3H_BUILD/install/local_setup.bash" ] && source "$A3H_BUILD/install/local_setup.bash"; set -u; export ROS_DOMAIN_ID=$A3H_DOMAIN; }

# v2_chain.sh에 넘길 집 PC 값(학원 PC 경로 대신)
export V2_ENV=$HERE/home_env.sh V2_INSTALL=$A3H_BUILD/install V2_ROOT=$A3H_ROOT V2_DOMAIN=$A3H_DOMAIN
export LOCK_A LOCK_B=$HOME/ros2camp/.a3h_gz.lock PRECHECK=$HERE/precheck_home.sh
# 12-11 19:58: 두 Gazebo가 처음 겹친 판이 둘 다 실시간 비 기준에 못 미쳐 두 번째 칸을 Gazebo에 쓰지 않기로 했다.
# 그래서 기본은 TWO_SLOT=0(남의 Gazebo가 있으면 기다림)과 칸 1이다. TWO_SLOT=1은 두 칸 규칙을 다시 열 때만 준다
export TWO_SLOT=${TWO_SLOT:-0}
export PRIORITY=1  # 잠금을 차례대로 기다려(flock) 쥐고 사슬이 끝날 때까지 놓지 않는다(남의 일은 끊지 않음)
export TUNE_LAUNCH_EXTRA="nav_map_variant:=a1"  # 좁은 틈 costmap 조건: 전역 1 cm 지도(4.1절)
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|plan_keep/decision|local_costmap/costmap|global_costmap/costmap|scan_filtered|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'
export GATE_CMD="python3 $HERE/a3h_judge.py --root $A3H_ROOT/sim --out $A3H_ROOT/gate --no-handoff --gate"

case "${1:-}" in
  build)
    env_on
    mkdir -p "$A3H_BUILD"
    # 12-11 19시부터 무거운 작업 칸이 둘(.heavy_run.lock · .heavy_run.lock2)이라 빈 칸을 잡는 공용 도우미를 쓴다
    bash "$HOME/ros2camp/heavy_slot.sh" nice -n 10 colcon build --base-paths "$REPO" --build-base "$A3H_BUILD/build" --install-base "$A3H_BUILD/install" \
      --symlink-install --packages-up-to fleet_gz_sim pode_delay_comp pode_timing_shim
    ;;
  check)
    env_on
    python3 "$HERE/check_setup.py" --install "$A3H_BUILD/install" || exit 1
    bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" --dry "$PLAN"
    ;;
  run)
    bash "$0" check || exit 1
    mkdir -p "$A3H_ROOT"
    echo "a3h commit $A3H_COMMIT $(date -Is)" >> "$A3H_ROOT/commits_a3h.txt"
    bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" "$PLAN"
    ;;
  judge)
    env_on
    python3 "$HERE/a3h_judge.py" --root "$A3H_ROOT/sim" --out "$REPO/results/2026-12-11/mppi_a3h/judge"
    ;;
  *) sed -n '2,13p' "$0"; exit 2 ;;
esac
