#!/usr/bin/env bash
# CI의 ros 작업(ROS 빌드 · 노드 시험)을 내 PC의 ROS 2 Jazzy로 돌린다. (docs/CI_안내.md 4-3)
#
#   bash tools/ci/run_ros_local.sh                       # CI와 같은 패키지 전부 (20~35분)
#   bash tools/ci/run_ros_local.sh fleet_manager central # 고른 패키지만
#   bash tools/ci/run_ros_local.sh --build-only          # 빌드만 (몇 분)
#
# - 빌드 결과는 저장소 밖 ~/.cache/iponic_ci 에 둔다. 내 작업 공간($IPONIC_WS)의 build · install은 건드리지 않는다.
#   (다른 곳을 쓰려면 IPONIC_CI_WS=폴더)
# - 시험 환경은 CI와 같다: ROS_DOMAIN_ID=42, 디스커버리는 이 PC 안(LOCALHOST)만, 디스커버리 서버 끔.
#   그래서 다른 PC의 로봇 · 팀원과 섞이지 않는다.
# - 파이썬 가상환경을 켠 터미널에서 돌리면 그 가상환경의 패키지(psycopg 등)로 시험한다.
# - service_bridge 시험은 DB가 필요하다. IFP_PG_DSN이 없고 ~/.pg_service.conf에 ifp_test_admin이 있으면 그것을 쓰고,
#   둘 다 없으면 service_bridge 시험만 건너뛴다(개발 규칙의 DB 준비 참고).
# - CI와 다른 점: rosdep · pip 설치를 하지 않는다(내 PC에 이미 깔린 것으로 돈다). 모자란 의존성은 아래 점검이 알려 준다.
set -u
cd "$(git rev-parse --show-toplevel)" || exit 1
REPO=$PWD

CI_PKGS=(fleet_manager central service_bridge fake_robots pode_fsm pode_nav_config pode_follow_wall pode_timing_shim)
SKIP_KEYS="rviz2 nav2_rviz_plugins python3-fastapi python3-uvicorn python3-websockets python3-httpx"
BUILD_ONLY=0
PKGS=()
for a in "$@"; do
  case "$a" in
    --build-only) BUILD_ONLY=1 ;;
    -h|--help) sed -n 2,16p "$0"; exit 0 ;;
    -*) echo "모르는 옵션: $a" >&2; exit 2 ;;
    *) PKGS+=("$a") ;;
  esac
done
[ "${#PKGS[@]}" -eq 0 ] && PKGS=("${CI_PKGS[@]}")

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "run_ros_local: ROS 2 Jazzy가 없습니다(/opt/ros/jazzy)." >&2
  exit 2
fi

# 내 작업 공간을 source한 터미널이어도 섞이지 않게, ROS 관련 경로를 비우고 /opt/ros만 다시 읽는다
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH \
      ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS FASTRTPS_DEFAULT_PROFILES_FILE
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# colcon을 어떤 파이썬으로 돌릴지: 켠 가상환경에서 colcon을 쓸 수 있으면 그것(가상환경 패키지로 시험)
COLCON=(colcon)
if [ -n "${VIRTUAL_ENV:-}" ] && python -c "import colcon_core" 2>/dev/null; then
  COLCON=(python -m colcon)
  echo "== 파이썬: 가상환경 $VIRTUAL_ENV"
else
  echo "== 파이썬: 시스템 python3 (가상환경을 켜지 않았거나 그 가상환경에서 colcon을 못 씀)"
fi
PY=$( [ "${COLCON[0]}" = python ] && echo python || echo /usr/bin/python3 )

WS=${IPONIC_CI_WS:-$HOME/.cache/iponic_ci}
mkdir -p "$WS"
BASE_PATHS=()
for d in arm bringup interfaces pc pode sim; do [ -d "$d" ] && BASE_PATHS+=("$d"); done
# 저장소 안의 .claude/worktrees 같은 다른 사본을 읽지 않도록 찾는 곳을 정한다
C=("${COLCON[@]}" --log-base "$WS/log")
WHERE=(--base-paths "${BASE_PATHS[@]}" --build-base "$WS/build" --install-base "$WS/install")

echo "== 의존성 점검 (rosdep check, 설치는 하지 않음)"
mapfile -t DEP_PATHS < <("${COLCON[@]}" list --base-paths "${BASE_PATHS[@]}" --packages-up-to "${PKGS[@]}" --paths-only)
if command -v rosdep >/dev/null 2>&1; then
  if ! rosdep check --rosdistro jazzy --ignore-src --from-paths "${DEP_PATHS[@]}" --skip-keys "$SKIP_KEYS" 2>&1 | tail -5; then
    echo "   (rosdep 점검을 하지 못했습니다. 빌드에서 실패하면 'rosdep install'로 모자란 것을 까세요)"
  fi
else
  echo "   rosdep이 없어 건너뜀"
fi
for m in psycopg fastapi pytest; do
  "$PY" -c "import $m" 2>/dev/null || echo "   ($PY 에 $m 이 없습니다. pc/requirements.txt를 가상환경에 설치하고 그 가상환경을 켜세요)"
done

TEST_PKGS=("${PKGS[@]}")
if [[ " ${PKGS[*]} " == *" service_bridge "* ]] && [ "$BUILD_ONLY" = 0 ]; then
  if [ -z "${IFP_PG_DSN:-}" ] && grep -qs '^\[ifp_test_admin\]' "$HOME/.pg_service.conf"; then
    export IFP_PG_DSN=service=ifp_test_admin
  fi
  if [ -z "${IFP_PG_DSN:-}" ] || ! "$PY" -c "import psycopg" 2>/dev/null; then
    echo "== service_bridge 시험은 건너뜀 (IFP_PG_DSN 또는 psycopg 없음. 빌드는 함)"
    TEST_PKGS=()
    for p in "${PKGS[@]}"; do [ "$p" != service_bridge ] && TEST_PKGS+=("$p"); done
  else
    echo "== service_bridge 시험 DB: IFP_PG_DSN=${IFP_PG_DSN%%password=*}"
  fi
fi

START=$SECONDS
echo "== colcon build (${PKGS[*]}) → $WS"
if ! "${C[@]}" build "${WHERE[@]}" --packages-up-to "${PKGS[@]}" --cmake-args -DCMAKE_BUILD_TYPE=Release; then
  echo "run_ros_local: 빌드 실패. 로그: $WS/log/latest_build"
  exit 1
fi
echo "   빌드 $(( (SECONDS - START) / 60 ))분 $(( (SECONDS - START) % 60 ))초"
[ "$BUILD_ONLY" = 1 ] && { echo "run_ros_local: 빌드만 통과"; exit 0; }
[ "${#TEST_PKGS[@]}" -eq 0 ] && { echo "run_ros_local: 시험할 패키지가 없습니다"; exit 0; }

set +u
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u
echo "== colcon test (${TEST_PKGS[*]}), 한 패키지씩 차례로"
"${C[@]}" test "${WHERE[@]}" --packages-select "${TEST_PKGS[@]}" --executor sequential \
  --event-handlers console_cohesion+ --pytest-args -rs
"${C[@]}" test-result --test-result-base "$WS/build" --verbose
rc=$?
echo "   전체 $(( (SECONDS - START) / 60 ))분"
if [ "$rc" = 0 ]; then echo "run_ros_local: 통과"; else echo "run_ros_local: 실패한 시험이 있습니다. 로그: $WS/log/latest_test"; fi
exit "$rc"
