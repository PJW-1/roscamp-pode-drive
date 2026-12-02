#!/usr/bin/env bash
# FollowWall 판정 12판(판정 10판 + 기준 2판) Gazebo 실행, 이 PC용, headless.
# 사용: run_all.sh [번호...]  (인자 없으면 1~12 전부)
# 끝나면(성공이든 실패든) 잠금을 풀고 $R.done을 남긴다.
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
LOCK=/home/ane/ros2camp/.heavy_run.lock
R=/home/ane/gz_runs/fw_c2c4
B=/home/ane/gg_build/fw-c2c4
W=/home/ane/ros2camp/wt/fw-c2c4
HELD=0
cleanup() {
  if [ "$HELD" = 1 ]; then rm -f "$LOCK/owner"; rmdir "$LOCK" 2>/dev/null; fi
  mkdir -p "$(dirname "$R")"; touch "$R.done"
}
trap cleanup EXIT
lpid=""; bpid=""; mpid=""
# INT/TERM: setsid로 띄운 지금 판(launch, bag, mover)을 먼저 멈춘 뒤 끝낸다(잠금은 EXIT trap이 푼다)
on_signal() {
  for g in $mpid $bpid $lpid; do stop_group "$g"; done
  exit 130
}
trap on_signal INT TERM
cd "$HOME" || exit 1

# 무거운 실행 공유 잠금(디렉터리)
if ! mkdir "$LOCK" 2>/dev/null; then
  echo "lock busy: $LOCK"; cat "$LOCK/owner" 2>/dev/null; exit 1
fi
HELD=1
echo "pid=$$ date=$(date -Is) script=$HERE/run_all.sh" > "$LOCK/owner"
# 다른 gz sim이 돌면 겹치지 않게 물러난다
if pgrep -f "gz sim" > /dev/null; then
  echo "gz sim already running; abort"; exit 1
fi

mkdir -p "$R"
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# launch는 자기 자식에게만 GZ_PARTITION=fleet_gz_<도메인> · GZ_IP를 준다(launch_parts.py). ref_mover.py가 같은
# Gazebo를 찾도록 여기서 같은 값을 내보낸다(12-03 첫 실행에서 빠져 참고 판 장애물을 놓지 못함).
# launch와 같게: 파티션은 이미 있으면 그대로, GZ_IP는 늘 127.0.0.1
export GZ_PARTITION=${GZ_PARTITION:-fleet_gz_77} GZ_IP=127.0.0.1
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS

# 설정 파일: 기본 파일에서 clean_edge_every만 1로
P=$R/fleet_params_edge1.yaml
sed 's/^clean_edge_every: 0 /clean_edge_every: 1 /' "$W/pc/fleet_core/fleet_core/data/fleet_params.yaml" > "$P"
grep -q '^clean_edge_every: 1 ' "$P" || { echo "params copy failed"; exit 1; }

stop_group() {  # $1 = pgid
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}

one() {  # $1 = 번호, $2 = on|off|ref_box|ref_person
  out=$R/$1_$2
  rm -rf "$out"; mkdir -p "$out"
  fw=false; case $2 in on|ref_*) fw=true;; esac
  cd "$out" || return 1
  t0=$(date +%s)
  echo "[$1_$2] start $(date -Is)" | tee "$out/run_meta.txt"
  setsid timeout -s INT -k 60 15m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      fleet_params_file:="$P" end_after_clean_laps:=1 cleaner_follow_wall:=$fw \
      result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state /pode3/FollowWall/state /pode3/cmd_vel \
      /pode3/sim/truth /pode3/odom /pode3/amcl_pose /pode3/is_rotating_to_heading \
      /pode3/scan /pode3/tf /pode3/tf_static /tf /tf_static > "$out/bag.log" 2>&1 &
  bpid=$!
  mpid=""
  mode=""
  case $2 in
    ref_box)    mode=box;;
    ref_person) mode=person;;
  esac
  if [ -n "$mode" ]; then
    setsid python3 "$HERE/ref_mover.py" --mode "$mode" --out "$out" > "$out/ref_mover.log" 2>&1 &
    mpid=$!
  fi
  # 메모리: 10 s마다 MemAvailable(MB)과 gz sim RSS 합(MB). 1500 MB 밑이면 판을 멈춘다
  echo "# t_s mem_available_mb gz_rss_mb" > "$out/mem.txt"
  while kill -0 $lpid 2>/dev/null; do
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
    echo "$(( $(date +%s) - t0 )) $avail $rss" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$1_$2] MEMSTOP MemAvailable ${avail} MB at $(( $(date +%s) - t0 ))s" | tee -a "$out/run_meta.txt"
      touch "$out/MEMSTOP"
      stop_group $lpid
      break
    fi
    sleep 10
  done
  wait $lpid; rc=$?
  echo "[$1_$2] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  if [ -n "$mpid" ]; then stop_group $mpid; fi
  stop_group $bpid
  stop_group $lpid
  sleep 3
  ps -eo pid,pgid,args | grep -E "gz sim|ros2 launch|ros2 bag|controller_server|component_container|parameter_bridge" \
    | grep -v grep >> "$out/leftover_ps.txt"
  ls "$out" >> "$out/run_meta.txt"
}

# 번호별 이름: 판정 10판은 on off off on on off off on on off, 기준 2판은 상자·사람
names=(x on off off on on off off on on off ref_box ref_person)
nums=("$@")
[ ${#nums[@]} -gt 0 ] || nums=(1 2 3 4 5 6 7 8 9 10 11 12)
for n in "${nums[@]}"; do
  [[ $n =~ ^([1-9]|1[0-2])$ ]] || { echo "bad number: $n"; exit 2; }
  one "$n" "${names[$n]}"
done
echo "all done $(date -Is)"
