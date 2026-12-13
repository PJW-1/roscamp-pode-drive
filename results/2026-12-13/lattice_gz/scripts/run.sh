#!/usr/bin/env bash
# D3 · D4 A3g + Lattice(goal relax) Gazebo 판(사용자 12-13 18:30 D)을 집 PC WSL에서 돈다. 기준 ../README.md 2절.
# 바탕은 C 판 브랜치(exp/a3g-smac2d-real-1213)와 같은 트리 + pode_goal_relax + D2 결과(조각 파일 · 고른 갈래)다.
#   bash run.sh build   # 이 worktree를 ~/gg_build/latgz에 colcon build(칸 2, nice 19, 코어 0-3, BUILD_TESTING OFF)
#   bash run.sh check   # 12-12 check.py + C cond_check.py + d_check.py + 칸 목록(v2_chain.sh --dry, D3 · D4)
#   bash run.sh d3      # 보기 판: plan_d3.txt, 화면 켬(gui:=true rviz:=true). 띄우기 전에 사용자에게 알린다
#   bash run.sh d4      # 정식 판: plan_d4.txt(장면 여섯 x Lattice 5판)
#   bash run.sh judge   # 조건 표(d_conditions.py) → 어긋남이 없으면 C의 __navfn 칸과 이 판의 __lattice 칸으로
#                       # 12-12 판정(judge_lattice.py) → ../judge/
# 환경 변수(괄호는 기본): LG_BUILD(~/gg_build/latgz) LG_ROOT(~/gz_runs/lattice_gz_2026-12-13) LG_DOMAIN(94)
#   LG_COMMIT(Windows git으로 구해 넘김) C_ROOT(~/gz_runs/a3g_smac2d_real_2026-12-13): NavFn 비교 칸이 있는 C 판 폴더
#   C_BUILD(~/gg_build/smacreal): C 판 설치본(C 조건 표를 다시 낼 때 씀)
#   LG_PLAN(plan_d4.txt): D4 무효 판을 보충할 때 <칸>_r1 줄만 든 계획 파일을 준다(12-12 criteria.md 4절, README 2.1)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
S12=$REPO/results/2026-12-12/a3g_smac2d/scripts
SC=$REPO/results/2026-12-13/a3g_smac2d_real/scripts
A3H=$REPO/results/2026-12-11/mppi_a3h/scripts
LG_BUILD=${LG_BUILD:-$HOME/gg_build/latgz}
LG_ROOT=${LG_ROOT:-$HOME/gz_runs/lattice_gz_2026-12-13}
LG_DOMAIN=${LG_DOMAIN:-94}
LG_COMMIT=${LG_COMMIT:-unknown}
C_ROOT=${C_ROOT:-$HOME/gz_runs/a3g_smac2d_real_2026-12-13}
C_BUILD=${C_BUILD:-$HOME/gg_build/smacreal}
unset GIT_DIR GIT_WORK_TREE
env_on() { set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; [ -f "$LG_BUILD/install/local_setup.bash" ] && source "$LG_BUILD/install/local_setup.bash"; set -u; export ROS_DOMAIN_ID=$LG_DOMAIN; }

export V2_ENV=$A3H/home_env.sh V2_INSTALL=$LG_BUILD/install V2_DOMAIN=$LG_DOMAIN
export LOCK_A=$HOME/ros2camp/.heavy_run.lock LOCK_B=$HOME/ros2camp/.a3gs_gz.lock PRECHECK=$A3H/precheck_home.sh
export TWO_SLOT=0 PRIORITY=1
EXTRA="nav_map_variant:=a1 wheel_shape:=real sim_amcl:=real"  # C 판과 같은 조건
export BENCH_BAG_REGEX='^/pode1/(robot_description|cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|plan_keep/decision|local_costmap/costmap|global_costmap/costmap|scan_filtered|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'

chain() {  # $1 = 계획 파일, $2 = 결과 폴더
  export V2_ROOT=$2
  bash "$0" check || exit 1
  mkdir -p "$2/sim"
  echo "lattice_gz commit $LG_COMMIT plan $1 extra '$TUNE_LAUNCH_EXTRA' $(date -Is)" >> "$2/commits.txt"
  python3 "$HERE/d_conditions.py" watch --root "$2" --until-pid $$ >> "$2/conditions.log" 2>&1 &
  REC=$!
  bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" "$1"; rc=$?
  kill "$REC" 2>/dev/null; wait "$REC" 2>/dev/null
  exit $rc
}

case "${1:-}" in
  build)
    env_on
    mkdir -p "$LG_BUILD"
    HEAVY_SLOT_ONLY=2 bash "$HOME/ros2camp/heavy_slot.sh" nice -n 19 taskset -c 0-3 colcon build --base-paths "$REPO" \
      --build-base "$LG_BUILD/build" --install-base "$LG_BUILD/install" --symlink-install \
      --packages-up-to fleet_gz_sim pode_delay_comp pode_timing_shim pode_nav_config pode_plan_keep pode_goal_relax \
      --cmake-args -DBUILD_TESTING=OFF
    ;;
  check)
    env_on
    python3 "$S12/check.py" --install "$LG_BUILD/install" || exit 1
    python3 "$SC/cond_check.py" --install "$LG_BUILD/install" || exit 1
    python3 "$HERE/d_check.py" --install "$LG_BUILD/install" || exit 1
    export TUNE_LAUNCH_EXTRA="$EXTRA"
    for p in plan_d3.txt plan_d4.txt; do
      V2_ROOT=$LG_ROOT/dry bash "$REPO/results/2026-12-09/mppi_v2/scripts/v2_chain.sh" --dry "$HERE/../$p" || exit 1
    done
    ;;
  d3)
    export TUNE_LAUNCH_EXTRA="$EXTRA gui:=true rviz:=true"
    chain "$HERE/../plan_d3.txt" "$LG_ROOT/d3"
    ;;
  d4)
    export TUNE_LAUNCH_EXTRA="$EXTRA"
    chain "${LG_PLAN:-$HERE/../plan_d4.txt}" "$LG_ROOT/d4"
    ;;
  judge)
    env_on
    out=$HERE/../judge; mkdir -p "$out"
    python3 "$HERE/d_conditions.py" table --root "$LG_ROOT/d4" --install "$LG_BUILD/install" > "$out/conditions.md"; crc=$?
    cat "$out/conditions.md"
    [ $crc = 0 ] || { echo "conditions mismatch: no verdict (README 2.3)" >&2; exit 3; }
    # C의 NavFn 비교 칸: C 판이 끝났고(모든 __navfn 칸 DONE) C 조건 표에 어긋난 칸이 없어야 판정한다(README 1절 D4)
    python3 "$SC/record_conditions.py" table --root "$C_ROOT" --install "$C_BUILD/install" > "$out/c_conditions.md"; ccrc=$?
    [ $ccrc = 0 ] || { echo "C conditions mismatch: no verdict (see $out/c_conditions.md)" >&2; exit 3; }
    nav=0
    for d in "$C_ROOT"/sim/*__navfn; do
      [ -d "$d" ] || continue; nav=$((nav + 1))
      [ -e "$d/DONE" ] || [ -e "$d/EARLY_STOP" ] || { echo "C cell $(basename "$d") not finished: no verdict" >&2; exit 3; }
    done
    [ $nav = 6 ] || { echo "C has $nav __navfn cells, not 6: no verdict" >&2; exit 3; }
    # 판정 폴더: C 판의 NavFn 칸과 이 판의 Lattice 칸을 한 폴더에 링크로 모은다(칸 폴더는 바꾸지 않음)
    J=$LG_ROOT/judge_root; rm -rf "$J"; mkdir -p "$J"
    # 링크하는 칸(보충 칸 _r1 포함)은 모두 끝난 칸이어야 한다(DONE, 또는 12-12 4절대로 판정에 쓰는 조기 종료
    # EARLY_STOP — v2_chain.sh는 조기 종료 칸에 DONE을 쓰지 않는다): 도는 중 · 끊긴 칸의 기록으로 판정하지 않음
    for d in "$C_ROOT"/sim/*__navfn* "$LG_ROOT"/d4/sim/*__lattice*; do
      [ -d "$d" ] || continue
      [ -e "$d/DONE" ] || [ -e "$d/EARLY_STOP" ] || { echo "cell $(basename "$d") not finished: no verdict" >&2; exit 3; }
      ln -s "$d" "$J/$(basename "$d")"
    done
    python3 "$HERE/judge_lattice.py" --root "$J" --out "$out"
    ;;
  *) sed -n '2,12p' "$0"; exit 2 ;;
esac
