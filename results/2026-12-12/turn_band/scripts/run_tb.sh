#!/usr/bin/env bash
# 감속 회전 구간 판(docs/turn_band_shim_2026-12-12.md 6절)을 집 PC WSL에서 돈다. 12-12에는 만들기만 했고 돌리지 않았다.
#   bash run_tb.sh build   # 이 worktree를 ~/gg_build/turnband에 colcon build(칸 2, nice 19, 코어 0-3)
#   bash run_tb.sh check   # 설치본 · 덮어쓰기 확인(A3h check_setup.py + tb_check.py), 칸 목록과 명령(v2_chain.sh --dry). Gazebo 없음
#   bash run_tb.sh run     # check가 통과하면 칸 하나(TB_drop)를 사슬로 돈다(무거운 작업 잠금을 차례대로 기다려 쥠)
#   bash run_tb.sh judge   # 판정 표(tb_judge.py) → results/2026-12-12/turn_band/judge/
# TB_COMMIT은 Windows git으로 구해 넘긴다(WSL git은 이 worktree를 못 읽는다):
#   TB_COMMIT=$(git -C C:/Users/pjw/ros2camp/wt/turnband-1212 rev-parse --short HEAD)   # Git Bash에서
# 환경 변수(괄호는 기본): TB_BUILD(~/gg_build/turnband) TB_ROOT(~/gz_runs/turn_band_2026-12-12) TB_DOMAIN(92, 시뮬 격리 검사 범위 43~101 안)
#   TB_SLOT(1): Gazebo 칸. 1 = ~/ros2camp/.heavy_run.lock, 2 = .heavy_run.lock2. 빌드는 늘 칸 2
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
A3H=$REPO/results/2026-12-11/mppi_a3h/scripts
TB_BUILD=${TB_BUILD:-$HOME/gg_build/turnband}
TB_ROOT=${TB_ROOT:-$HOME/gz_runs/turn_band_2026-12-12}
TB_DOMAIN=${TB_DOMAIN:-92}
TB_COMMIT=${TB_COMMIT:-unknown}
TB_SLOT=${TB_SLOT:-1}
case $TB_SLOT in 1) LOCK_A=$HOME/ros2camp/.heavy_run.lock ;; 2) LOCK_A=$HOME/ros2camp/.heavy_run.lock2 ;; *) echo "TB_SLOT must be 1 or 2"; exit 2 ;; esac
PLAN=$REPO/results/2026-12-12/turn_band/plan_tb.txt
unset GIT_DIR GIT_WORK_TREE
env_on() { set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; [ -f "$TB_BUILD/install/local_setup.bash" ] && source "$TB_BUILD/install/local_setup.bash"; set -u; export ROS_DOMAIN_ID=$TB_DOMAIN; }

# v2_chain.sh에 넘길 집 PC 값(A3h 판과 같은 환경 · 칸 앞 확인)
export V2_ENV=$A3H/home_env.sh V2_INSTALL=$TB_BUILD/install V2_ROOT=$TB_ROOT V2_DOMAIN=$TB_DOMAIN
export LOCK_A LOCK_B=$HOME/ros2camp/.tb_gz.lock PRECHECK=$A3H/precheck_home.sh
export TWO_SLOT=${TWO_SLOT:-0}  # A3h와 같음: 남의 Gazebo가 있으면 기다림
export PRIORITY=1  # 잠금을 차례대로 기다려(flock) 쥐고 사슬이 끝날 때까지 놓지 않는다(남의 일은 끊지 않음)
export TUNE_LAUNCH_EXTRA="nav_map_variant:=a1"  # 좁은 틈 costmap 조건: 전역 1 cm 지도(A3h와 같음)
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|plan_keep/decision|local_costmap/costmap|global_costmap/costmap|scan_filtered|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'

case "${1:-}" in
  build)
    env_on
    mkdir -p "$TB_BUILD"
    HEAVY_SLOT_ONLY=2 bash "$HOME/ros2camp/heavy_slot.sh" nice -n 19 taskset -c 0-3 colcon build --base-paths "$REPO" \
      --build-base "$TB_BUILD/build" --install-base "$TB_BUILD/install" --symlink-install \
      --packages-up-to fleet_gz_sim pode_delay_comp pode_timing_shim pode_turn_band
    ;;
  check)
    env_on
    python3 "$A3H/check_setup.py" --install "$TB_BUILD/install" || exit 1
    python3 "$HERE/tb_check.py" --install "$TB_BUILD/install" || exit 1
    bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" --dry "$PLAN"
    ;;
  run)
    bash "$0" check || exit 1
    mkdir -p "$TB_ROOT"
    echo "tb commit $TB_COMMIT $(date -Is)" >> "$TB_ROOT/commits_tb.txt"
    bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" "$PLAN"
    ;;
  judge)
    env_on
    python3 "$HERE/tb_judge.py" --root "$TB_ROOT/sim" --out "$REPO/results/2026-12-12/turn_band/judge"
    ;;
  *) sed -n '2,10p' "$0"; exit 2 ;;
esac
