# shellcheck shell=bash
# 좁은 틈 costmap 회귀 판(2026-12-11, 집 PC WSL)의 실행기가 함께 쓰는 것. run_all.sh와 장면 실행기가 source한다.
# 환경 변수
#   BUILD_DIR        시험할 colcon install 폴더(꼭 줌)
#   R                판 폴더 뿌리(기본 ~/gz_runs/ngc1211). 장면마다 R/<장면>
#   HEAVY_LOCK       무거운 작업 잠금 파일(기본 ~/ros2camp/.heavy_run.lock). 부르는 사람이 바깥에서 flock으로 쥔다
#   HEAVY_LOCK_HELD  1이어야 돈다(바깥에서 쥐었다는 표시). 여기서는 잠금을 다시 잡지 않고 쥐어져 있는지만 본다
#   W6_ENV           ROS · 의존 꾸러미 환경(기본 /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh)
#   GZ_CHAIN · GZ_GUARD_DIR  gz_guard.sh 사슬 표지와 기록 폴더(run_all.sh가 준다. 없으면 guard_on이 정함)
# ROS setup 스크립트가 빈 변수를 읽으므로 set -u를 쓰지 않는다
NGC_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
R=${R:-$HOME/gz_runs/ngc1211}
HEAVY_LOCK=${HEAVY_LOCK:-$HOME/ros2camp/.heavy_run.lock}
W6_ENV=${W6_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}
export R HEAVY_LOCK W6_ENV
# shellcheck disable=SC1091
. "$NGC_DIR/heavy_lock.sh"

# 무거운 작업 잠금을 바깥 flock $HEAVY_LOCK ...이 잠근 fd(물려받음)로 쥐고 있는가(heavy_lock.sh). 남이 쥔 잠금이나 바깥 flock 없음이면 멈춘다
heavy_check() {
  [ "${HEAVY_LOCK_HELD:-}" = 1 ] || { echo "HEAVY_LOCK_HELD=1 is not set: run inside flock $HEAVY_LOCK"; return 1; }
  [ -f "$HEAVY_LOCK" ] || { echo "no lock file $HEAVY_LOCK"; return 1; }
  heavy_lock_mine "$HEAVY_LOCK" || { echo "$HEAVY_LOCK is not held through this run's flock fd (no outer flock, or another job holds it)"; return 1; }
}

need_build() {
  [ -n "${BUILD_DIR:-}" ] && [ -f "$BUILD_DIR/local_setup.bash" ] \
    || { echo "BUILD_DIR must be a colcon install folder with local_setup.bash (BUILD_DIR='${BUILD_DIR:-}')"; return 1; }
}

# 도메인은 70 ~ 79만(집 PC의 pc · central 시험이 57 ~ 66을 고정으로 쓴다)
# 70 ~ 99만 받는다(57 ~ 66은 집 PC central 시험). 12-11 19시부터 Gazebo 두 칸이라 다른 창이 80 ~ 99를 쓸 수 있다. 판 앞 precheck가 도메인이 비었는지 본다
domain_ok() { case $1 in [7-9][0-9]) return 0 ;; *) echo "domain $1 is not in 70..99"; return 1 ;; esac; }

# 판 셸 환경: $1 도메인, $2 GZ_PARTITION
ros_env() {
  domain_ok "$1" || return 1
  # shellcheck disable=SC1090
  source "$W6_ENV" || { echo "no env $W6_ENV"; return 1; }
  # shellcheck disable=SC1091
  source "$BUILD_DIR/local_setup.bash" || { echo "no build at $BUILD_DIR"; return 1; }
  export ROS_DOMAIN_ID=$1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GALLIUM_DRIVER=d3d12 GZ_PARTITION=$2
  unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT RMW_IMPLEMENTATION \
        FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
}

# 메모리 안전장치(12-07 gz_guard.sh, 12-10 G4 gz1.sh와 같은 쓰임): 판 앞 gz_guard_pre, 판 뒤 gz_guard_post.
# 사슬 표지(GZ_CHAIN)를 가진 남은 프로세스를 판 뒤에 정리한다. STOP 표지가 생기면 다음 판은 돌지 않는다
guard_on() {
  export GZ_CHAIN=${GZ_CHAIN:-ngc1211_$$} GZ_GUARD_DIR=${GZ_GUARD_DIR:-$R/guard}
  mkdir -p "$GZ_GUARD_DIR"
  # shellcheck disable=SC1091
  . "$NGC_DIR/gz_guard.sh"
}

# 그 도메인(localhost)에 다른 노드의 토픽이 없어야 한다(12-10 rotate_safe precheck.sh). 0 비어 있음
# 무효 판 바로 뒤에는 앞 판 노드가 아직 꺼지는 중이라 도메인이 잠깐 안 비어 보인다(12-11 19:54 창 2 G4 try 2).
# 10 s 간격으로 여섯 번까지 다시 본다. 판은 도메인이 빈 것을 확인한 뒤에만 시작한다(확인을 푼 것이 아님)
PRECHECK_TRIES=${PRECHECK_TRIES:-6}
case "$PRECHECK_TRIES" in ''|*[!0-9]*|0*) echo "PRECHECK_TRIES must be a positive integer without leading zeros (got '$PRECHECK_TRIES')" >&2; exit 1 ;; esac
precheck() {
  local n
  for n in $(seq 1 "$PRECHECK_TRIES"); do
    bash "$NGC_DIR/lap/precheck.sh" "$1" && return 0
    [ "$n" -lt "$PRECHECK_TRIES" ] && { echo "precheck try $n failed, again in 10 s"; sleep 10; }
  done
  return 1
}

say() { echo "$(date '+%F %T') $*" | tee -a "${LOG:-/dev/null}"; }

# move_aside <판 폴더> <꼬리>: 판 폴더를 <판 폴더>.<꼬리>_<시각>으로 옮긴다. 그 이름이 이미 있거나 옮기기에 실패하면 1
# (mv가 있는 폴더 안으로 옮기거나, 옮기지 못한 폴더를 다음 시도가 지우지 않게)
move_aside() {
  local dest
  dest="$1.$2_$(date +%m%d_%H%M%S)"
  [ -e "$dest" ] && { echo "move_aside: $dest exists"; return 1; }
  mv -T "$1" "$dest"
}
