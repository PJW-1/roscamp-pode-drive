#!/usr/bin/env bash
# A3g + NavFn / Smac 2D Gazebo 다시(사용자 12-13 18:30 C)를 집 PC WSL에서 돈다. 기준 ../README.md 2절
# (= 12-12 판 results/2026-12-12/a3g_smac2d/criteria.md 4 ~ 6절 그대로). 바뀐 것은 조건(새 시뮬 AMCL, 실물 폭 바퀴)뿐이다.
#   bash run.sh build   # 이 worktree를 ~/gg_build/smacreal에 colcon build(칸 2, nice 19, 코어 0-3)
#   bash run.sh check   # 12-12 check.py + 조건 확인(cond_check.py) + 칸 목록(v2_chain.sh --dry). Gazebo 없음
#   bash run.sh run     # check가 통과하면 12-12 plan.txt 칸을 사슬로 돈다(칸 1 잠금을 차례대로 기다려 쥠).
#                       # 칸마다 launch가 넘긴 시뮬 Nav2 설정을 복사해 두고, bag에 robot_description을 담는다(record_conditions.py)
#   bash run.sh judge   # 판정 표(12-12 judge.py) → ../judge/, 칸 조건 표 → ../judge/conditions.md
# AS_COMMIT은 Windows git으로 구해 넘긴다(WSL git은 이 worktree를 못 읽는다):
#   AS_COMMIT=$(git -C C:/Users/pjw/ros2camp/wt/smacreal-1213 rev-parse --short HEAD)   # Git Bash에서
# 환경 변수(괄호는 기본): AS_BUILD(~/gg_build/smacreal) AS_ROOT(~/gz_runs/a3g_smac2d_real_2026-12-13) AS_DOMAIN(92)
#   AS_PLAN(12-12 plan.txt): 무효 판을 다시 돌 때 <칸>_r1 줄만 든 계획 파일을 준다(12-12 criteria.md 4절)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
S12=$REPO/results/2026-12-12/a3g_smac2d/scripts
A3H=$REPO/results/2026-12-11/mppi_a3h/scripts
AS_BUILD=${AS_BUILD:-$HOME/gg_build/smacreal}
AS_ROOT=${AS_ROOT:-$HOME/gz_runs/a3g_smac2d_real_2026-12-13}
AS_DOMAIN=${AS_DOMAIN:-92}
AS_COMMIT=${AS_COMMIT:-unknown}
PLAN=${AS_PLAN:-$S12/../plan.txt}
LOCK_A=$HOME/ros2camp/.heavy_run.lock
unset GIT_DIR GIT_WORK_TREE
env_on() { set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; [ -f "$AS_BUILD/install/local_setup.bash" ] && source "$AS_BUILD/install/local_setup.bash"; set -u; export ROS_DOMAIN_ID=$AS_DOMAIN; }

export V2_ENV=$A3H/home_env.sh V2_INSTALL=$AS_BUILD/install V2_ROOT=$AS_ROOT V2_DOMAIN=$AS_DOMAIN
export LOCK_A LOCK_B=$HOME/ros2camp/.a3gs_gz.lock PRECHECK=$A3H/precheck_home.sh
export TWO_SLOT=0  # 남의 Gazebo가 있으면 기다림
export PRIORITY=1  # 잠금을 차례대로 기다려(flock) 쥐고 사슬이 끝날 때까지 놓지 않는다(남의 일은 끊지 않음)
# 12-12 판과 같은 전역 1 cm 지도에, 바뀐 조건 둘을 기본값에 기대지 않고 적어 준다
export TUNE_LAUNCH_EXTRA="nav_map_variant:=a1 wheel_shape:=real sim_amcl:=real"
# 12-12와 같은 토픽에 robot_description 하나를 더 담는다(판 뒤 바퀴 충돌 모양 확인, README 2.2)
export BENCH_BAG_REGEX='^/pode1/(robot_description|cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|plan_keep/decision|local_costmap/costmap|global_costmap/costmap|scan_filtered|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'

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
    python3 "$S12/check.py" --install "$AS_BUILD/install" || exit 1
    python3 "$HERE/cond_check.py" --install "$AS_BUILD/install" || exit 1
    bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" --dry "$PLAN"
    ;;
  run)
    for f in judge.py test_judge.py; do  # 판정 도구는 12-12 것 그대로
      [ -f "$S12/$f" ] || { echo "missing $S12/$f" >&2; exit 1; }
    done
    bash "$0" check || exit 1
    mkdir -p "$AS_ROOT/sim"
    echo "a3g_smac2d_real commit $AS_COMMIT plan $PLAN extra '$TUNE_LAUNCH_EXTRA' $(date -Is)" >> "$AS_ROOT/commits_as.txt"
    # 판 중에는 파일 복사만 한다(ROS를 부르지 않음): launch가 넘긴 시뮬 Nav2 설정을 conditions/로
    python3 "$HERE/record_conditions.py" watch --root "$AS_ROOT" --until-pid $$ >> "$AS_ROOT/conditions.log" 2>&1 &
    REC=$!
    bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" "$PLAN"; rc=$?
    kill "$REC" 2>/dev/null; wait "$REC" 2>/dev/null
    exit $rc
    ;;
  judge)
    env_on
    mkdir -p "$HERE/../judge"
    # 조건이 어긋난 칸이 있으면 판정하지 않는다(README 2.2): 그 칸 폴더를 옮기고 같은 이름으로 5판을 다시 돈다
    python3 "$HERE/record_conditions.py" table --root "$AS_ROOT" --install "$AS_BUILD/install" > "$HERE/../judge/conditions.md"; crc=$?
    cat "$HERE/../judge/conditions.md"
    [ $crc = 0 ] || { echo "conditions mismatch: no verdict (move the cell aside and rerun it, README 2.2)" >&2; exit 3; }
    python3 "$S12/judge.py" --root "$AS_ROOT/sim" --out "$HERE/../judge"
    ;;
  *) sed -n '2,13p' "$0"; exit 2 ;;
esac
