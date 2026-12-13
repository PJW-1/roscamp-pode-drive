#!/usr/bin/env bash
# A3g + NavFn / Smac 2D Gazebo(12-12 20:10 사용자 지시, 집 PC 잠금 5번)를 집 PC WSL에서 돈다. 기준 ../criteria.md
#   bash run.sh build   # 이 worktree를 ~/gg_build/a3gsmac에 colcon build(칸 2, nice 19, 코어 0-3)
#   bash run.sh check   # 설치본 · 덮어쓰기 · 장면 확인(check.py)과 칸 목록(v2_chain.sh --dry). Gazebo 없음
#   bash run.sh run     # check가 통과하면 plan.txt 칸을 사슬로 돈다(칸 1 잠금을 차례대로 기다려 쥠, 남의 일은 끊지 않음)
#   bash run.sh judge   # 판정 표(judge.py) → ../judge/
# 틀은 감속 회전 구간 판(feat/turn-band-shim-2026-12-12 run_tb.sh)과 같다: v2_chain.sh · tune_cell.sh · run_bench.sh,
# 명령 응답 모형 v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072(v2_chain.sh RESP), 전역 1 cm 지도, 라이다 잡음 0.003.
# AS_COMMIT은 Windows git으로 구해 넘긴다(WSL git은 이 worktree를 못 읽는다):
#   AS_COMMIT=$(git -C C:/Users/pjw/ros2camp/wt/a3gsmac-1212 rev-parse --short HEAD)   # Git Bash에서
# 환경 변수(괄호는 기본): AS_BUILD(~/gg_build/a3gsmac) AS_ROOT(~/gz_runs/a3g_smac2d_2026-12-12) AS_DOMAIN(92)
#   AS_PLAN(../plan.txt): 무효 판을 다시 돌 때 <칸>_r1 줄만 든 계획 파일을 준다(criteria.md 4절)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
A3H=$REPO/results/2026-12-11/mppi_a3h/scripts
AS_BUILD=${AS_BUILD:-$HOME/gg_build/a3gsmac}
AS_ROOT=${AS_ROOT:-$HOME/gz_runs/a3g_smac2d_2026-12-12}
AS_DOMAIN=${AS_DOMAIN:-92}
AS_COMMIT=${AS_COMMIT:-unknown}
PLAN=${AS_PLAN:-$HERE/../plan.txt}
LOCK_A=$HOME/ros2camp/.heavy_run.lock
unset GIT_DIR GIT_WORK_TREE
env_on() { set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; [ -f "$AS_BUILD/install/local_setup.bash" ] && source "$AS_BUILD/install/local_setup.bash"; set -u; export ROS_DOMAIN_ID=$AS_DOMAIN; }

export V2_ENV=$A3H/home_env.sh V2_INSTALL=$AS_BUILD/install V2_ROOT=$AS_ROOT V2_DOMAIN=$AS_DOMAIN
export LOCK_A LOCK_B=$HOME/ros2camp/.a3gs_gz.lock PRECHECK=$A3H/precheck_home.sh
export TWO_SLOT=0  # 남의 Gazebo가 있으면 기다림
export PRIORITY=1  # 잠금을 차례대로 기다려(flock) 쥐고 사슬이 끝날 때까지 놓지 않는다(남의 일은 끊지 않음)
export TUNE_LAUNCH_EXTRA="nav_map_variant:=a1"  # 전역 1 cm 지도(감속 회전 구간 판 · smac2d 판과 같음)
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|plan_keep/decision|local_costmap/costmap|global_costmap/costmap|scan_filtered|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'

case "${1:-}" in
  build)
    env_on
    mkdir -p "$AS_BUILD"
    HEAVY_SLOT_ONLY=2 bash "$HOME/ros2camp/heavy_slot.sh" nice -n 19 taskset -c 0-3 colcon build --base-paths "$REPO" \
      --build-base "$AS_BUILD/build" --install-base "$AS_BUILD/install" --symlink-install \
      --packages-up-to fleet_gz_sim pode_delay_comp pode_timing_shim pode_nav_config pode_plan_keep
    ;;
  check)
    env_on
    python3 "$HERE/check.py" --install "$AS_BUILD/install" || exit 1
    bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" --dry "$PLAN"
    ;;
  run)
    for f in judge.py test_judge.py; do  # 판정 도구는 판 전에(criteria.md 6절)
      [ -f "$HERE/$f" ] || { echo "missing $f: write and commit the judge before any run" >&2; exit 1; }
    done
    bash "$0" check || exit 1
    mkdir -p "$AS_ROOT"
    echo "a3g_smac2d commit $AS_COMMIT plan $PLAN $(date -Is)" >> "$AS_ROOT/commits_as.txt"
    bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" "$PLAN"
    ;;
  judge)
    env_on
    python3 "$HERE/judge.py" --root "$AS_ROOT/sim" --out "$HERE/../judge"
    ;;
  *) sed -n '2,13p' "$0"; exit 2 ;;
esac
