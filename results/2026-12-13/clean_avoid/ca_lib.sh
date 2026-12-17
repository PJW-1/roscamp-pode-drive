# shellcheck shell=bash
# clean_avoid 판 실행기(run_ca.sh · run_h4_ca.sh)가 함께 쓰는 함수. source 전용.
# 환경 변수
#   CA_INSTALL      시험할 colcon install 폴더(꼭 줌, local_setup.bash가 있어야 함)
#   CA_RUNS         판 폴더 뿌리(기본 ~/gz_runs/ca1213)
#   HEAVY_LOCK      무거운 작업 잠금(기본 ~/ros2camp/.heavy_run.lock). 판마다 이 실행기가 flock으로 쥐고 판 끝에 놓는다
#   CA_LOCK_WAIT_S  잠금을 기다릴 상한(초). 비우거나 0이면 끝까지 기다린다
#   W6_ENV          ROS · 의존 꾸러미 환경(기본 /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh)
# ROS setup 스크립트가 빈 변수를 읽으므로 set -u를 쓰지 않는다
CA_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
LAP_DIR=$(cd "$CA_DIR/../../2026-12-11/narrow_gap_costmap/scripts/lap" && pwd)
CA_RUNS=${CA_RUNS:-$HOME/gz_runs/ca1213}
HEAVY_LOCK=${HEAVY_LOCK:-$HOME/ros2camp/.heavy_run.lock}
W6_ENV=${W6_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}
LOCK_FD=7
LOCK_HELD=""
lpid=""; bpid=""; wpid=""

# /proc/<pid>/stat의 시작 시각(부팅 뒤 클록 틱). PID가 다른 프로세스에 다시 쓰였는지 stop_ca.sh가 견준다
start_time() { sed 's/.*) //' "/proc/$1/stat" 2>/dev/null | cut -d' ' -f20; }

say() { echo "$(date '+%F %T') $*" | tee -a "${LOG:-/dev/null}"; }

need_install() {
  [ -n "${CA_INSTALL:-}" ] && [ -f "$CA_INSTALL/local_setup.bash" ] \
    || { echo "CA_INSTALL must be a colcon install folder with local_setup.bash (CA_INSTALL='${CA_INSTALL:-}')"; return 1; }
}

# 70 ~ 99만(57 ~ 66은 집 PC central 시험). 다른 세션이 쓰는 도메인은 판 앞 precheck가 잡는다
domain_ok() { case $1 in [7-9][0-9]) return 0 ;; *) echo "domain '$1' is not in 70..99"; return 1 ;; esac; }

# 무거운 작업 잠금을 이 셸의 fd 7로 쥔다(판 끝 heavy_unlock에서 놓는다). 판 프로세스에는 fd 7을 넘기지 않는다(7>&-)
heavy_lock() {
  [ -f "$HEAVY_LOCK" ] || { echo "no lock file $HEAVY_LOCK"; return 1; }
  eval "exec $LOCK_FD>>\"\$HEAVY_LOCK\"" || return 1
  say "waiting for the heavy lock $HEAVY_LOCK"
  if [ -n "${CA_LOCK_WAIT_S:-}" ] && [ "${CA_LOCK_WAIT_S}" != 0 ]; then
    flock -w "$CA_LOCK_WAIT_S" "$LOCK_FD" || { echo "heavy lock not free after $CA_LOCK_WAIT_S s"; eval "exec $LOCK_FD>&-"; return 1; }
  else
    flock "$LOCK_FD" || return 1
  fi
  LOCK_HELD=1
  say "heavy lock taken"
}
heavy_unlock() {
  [ -n "$LOCK_HELD" ] || return 0
  flock -u "$LOCK_FD"; eval "exec $LOCK_FD>&-"
  LOCK_HELD=""
  say "heavy lock released"
}

# 내가 띄우지 않은 Gazebo가 있으면 끝날 때까지 기다린다(잠금을 쥔 채. 프로그램 이름과 첫 인자만 본다)
wait_other_gz() {
  local said=""
  while pgrep -f '^([^ ]*ruby[^ ]* )?([^ ]*/)?gz[ ]sim' > /dev/null; do
    [ -n "$said" ] || { say "another Gazebo is running: waiting"; said=1; }
    sleep 10
  done
}

# 판 셸 환경: $1 도메인, $2 GZ_PARTITION
ros_env() {
  domain_ok "$1" || return 1
  # shellcheck disable=SC1090
  source "$W6_ENV" || { echo "no env $W6_ENV"; return 1; }
  # shellcheck disable=SC1091
  source "$CA_INSTALL/local_setup.bash" || { echo "no build at $CA_INSTALL"; return 1; }
  export ROS_DOMAIN_ID=$1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=$2 GZ_IP=127.0.0.1
  [ -e /dev/dxg ] && export GALLIUM_DRIVER=d3d12  # WSL에서만
  unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT RMW_IMPLEMENTATION \
        FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
}

# 그 도메인(localhost)이 비었나(12-11 lap/precheck.sh). 앞 판 노드가 꺼지는 중일 수 있어 10 s 간격 여섯 번까지
precheck() {
  local n
  for n in 1 2 3 4 5 6; do
    bash "$LAP_DIR/precheck.sh" "$1" 7>&- && return 0
    [ "$n" -lt 6 ] && { echo "precheck try $n failed, again in 10 s"; sleep 10; }
  done
  return 1
}

# 관제 파라미터 사본 $1(설치본 fleet_params.yaml에서 ca_scenes.PARAMS 네 키의 줄만 바꾼다).
# 설치본에 키가 없으면(clean_avoid가 없는 빌드) 멈춘다. 진짜 load_params로 읽어 바뀐 키가 그 넷 안이고 값이 맞는지 본다
make_params() {
  local out=$1 src key val
  src=$(python3 -c "import fleet_core.common.params as p; print(p.DEFAULT_PARAMS)") \
    || { echo "cannot find the installed fleet_params.yaml"; return 1; }
  cp "$src" "$out" || return 1
  while read -r key val; do
    [ -n "$key" ] || continue
    grep -qE "^$key:" "$out" || { echo "params: $key not in $src (build the branch that adds it)"; return 1; }
    sed -i -E "s/^$key: *[^ #]+( +#|\$)/$key: $val\1/" "$out"
    # 값의 점은 글자 그대로([.]): 0.115가 0x115 같은 줄과 맞지 않게
    grep -qE "^$key: ${val//./[.]}( |\$)" "$out" || { echo "params: $key not set to $val"; return 1; }
  done < <(python3 -c "import sys; sys.path.insert(0, '$CA_DIR'); import ca_scenes as c
print('\n'.join(f'{k} {v}' for k, v in c.PARAMS.items()))")
  python3 - "$src" "$out" "$CA_DIR" <<'PY'
import sys
from dataclasses import asdict
import yaml
from fleet_core.common.params import load_params
sys.path.insert(0, sys.argv[3])
import ca_scenes
a, b = asdict(load_params(sys.argv[1])), asdict(load_params(sys.argv[2]))
diff = {k: (a[k], b[k]) for k in a if a[k] != b[k]}
want = {k: yaml.safe_load(v) for k, v in ca_scenes.PARAMS.items()}
bad = {k: b.get(k, "<missing>") for k, v in want.items() if b.get(k, "<missing>") != v}
if set(diff) - set(want) or bad:
    sys.exit(f"params copy check failed: other keys changed {sorted(set(diff) - set(want))}, wrong values {bad}")
print("params src", sys.argv[1], "diff", diff)
PY
}

# CA_WHEEL(사용자 12-13 18:30 지시 A3: 창 3 실물 폭 바퀴가 준비됐으면 real, 아니면 disc). 비우면 launch 인자를 붙이지 않는다
# (설치본 기본). 값은 real · disc · sphere만. 붙일 인자 하나를 찍는다(없으면 빈 줄)
wheel_arg() {
  case ${CA_WHEEL:-} in
    "") echo "" ;;
    real|disc|sphere) echo "wheel_shape:=$CA_WHEEL" ;;
    *) echo "CA_WHEEL must be real, disc or sphere, got '$CA_WHEEL'" >&2; return 1 ;;
  esac
}

# 설치본 gz.launch.py가 launch 인자 $1을 선언하는가(선언하지 않은 인자는 ros2 launch가 말없이 버린다)
launch_arg_declared() {
  local gzl
  gzl=$(python3 -c "from ament_index_python.packages import get_package_share_directory as g; print(g('fleet_gz_sim'))")/launch/gz.launch.py
  grep -qE "^[[:space:]]*[\"']$1[\"'][[:space:]]*:" "$gzl" || { echo "launch arg $1 is not declared in $gzl"; return 1; }
}

stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
# launch에만 SIGINT(자식을 launch가 차례로 끈다). 60 s 안에 안 끝나면 묶음 전체를 끈다(12-11 run_h4.sh와 같다). $1 = 판 폴더
stop_launch() {
  [ -n "$lpid" ] || return 0
  kill -INT "$lpid" 2>/dev/null
  for _ in $(seq 1 60); do kill -0 "$lpid" 2>/dev/null || { stop_group "$lpid"; return 0; }; sleep 1; done
  echo "launch still alive 60 s after SIGINT: stopping the whole group" | tee -a "$1/run_meta.txt"
  stop_group "$lpid"
}
# 판 프로세스를 모두 끈다(감시 도구, launch, bag 차례). 신호로 끝날 때와 판 끝에 부른다
stop_all() {
  stop_group "$wpid"; wpid=""
  stop_launch "${1:-/tmp}"; lpid=""
  stop_group "$bpid"; bpid=""
}

# 판 뒤에 이 도메인에서 남은 ros2 bag record · launch · gz sim(환경의 ROS_DOMAIN_ID로 찾음)을 적는다
leftover_in_domain() {
  local p
  for p in $(pgrep -f "ros2 bag record|ros2 launch|gz sim" 2>/dev/null); do
    tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$1" && echo "$p $(tr '\0' ' ' < "/proc/$p/cmdline" | cut -c1-160)"
  done
}
