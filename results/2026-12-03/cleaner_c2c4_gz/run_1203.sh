#!/usr/bin/env bash
# 12-03 학원 PC: FollowWall 참고 판(충돌 검사 켬 4판)과 기준 2 원인 가르기 판(6판), headless.
# 사용: run_1203.sh <이름...>   이름: c1 c2(원기둥, 충돌 검사 켬) c3 c4(장애물 없음, 충돌 검사 켬) b1~b6(FollowWall 켬, 기본)
# 판마다 실시간 비가 0.9 밑이면 그 판을 <이름>.discard_<시각>으로 옮기고 다시 돈다(두 번까지: 잠금을 쥔 시간에 끝을 두려고).
# 세 번 모두 밑이면 그 이름은 판이 없다고 적고, 끝 코드 3으로 끝난다.
# 이미 있는 판 폴더는 덮어쓰지 않는다(있으면 시작하지 않는다). 잠금을 쥔 실행만 끝날 때 잠금을 풀고 $R.done을 남긴다.
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
LOCK=/home/ane/ros2camp/.heavy_run.lock
R=/home/ane/gz_runs/fw_c2c4_1203
B=/home/ane/gg_build/fw-c2c4-1203
W=/home/ane/ros2camp/wt/fw-c2c4-1203
MOVER=$W/results/2026-12-02/cleaner_c2c4_gz/ref_mover.py
DOMAIN=61
HELD=0
cleanup() {
  if [ "$HELD" = 1 ]; then
    rm -f "$LOCK/owner"; rmdir "$LOCK" 2>/dev/null
    mkdir -p "$(dirname "$R")"; touch "$R.done"
  fi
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
[ $# -gt 0 ] || { echo "usage: run_1203.sh <c1..c4|b1..b6>..."; exit 2; }
folder() {  # $1 = 짧은 이름 -> 판 폴더 이름
  case $1 in
    c1|c2) echo "$1_ref_person_cc";;
    c3|c4) echo "$1_lap_cc";;
    *)     echo "$1_on";;
  esac
}
seen=" "
for n in "$@"; do
  [[ $n =~ ^(c[1-4]|b[1-6])$ ]] || { echo "bad name: $n"; exit 2; }
  case $seen in *" $n "*) echo "name given twice: $n"; exit 2;; esac
  seen="$seen$n "
  [ ! -e "$R/$(folder "$n")" ] || { echo "run folder exists, not overwriting: $R/$(folder "$n")"; exit 2; }
done

# 무거운 실행 공유 잠금(디렉터리)
if ! mkdir "$LOCK" 2>/dev/null; then
  echo "lock busy: $LOCK"; cat "$LOCK/owner" 2>/dev/null; exit 1
fi
HELD=1
echo "fw_c2c4_1203 pid=$$ date=$(date -Is) script=$HERE/run_1203.sh runs=$*" > "$LOCK/owner"
rm -f "$R.done"
# 다른 gz sim이 돌면 겹치지 않게 물러난다
if pgrep -f "gz sim" > /dev/null; then
  echo "gz sim already running; abort"; exit 1
fi

mkdir -p "$R"
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# launch는 자기 자식에게만 GZ_PARTITION · GZ_IP를 준다. ref_mover.py가 같은 Gazebo를 찾도록 같은 값을 내보낸다
export GZ_PARTITION=fleet_gz_$DOMAIN GZ_IP=127.0.0.1
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS

# 설정 파일: 기본 파일에서 clean_edge_every만 1로
P=$R/fleet_params_edge1.yaml
sed 's/^clean_edge_every: 0 /clean_edge_every: 1 /' "$W/pc/fleet_core/fleet_core/data/fleet_params.yaml" > "$P"
grep -q '^clean_edge_every: 1 ' "$P" || { echo "params copy failed"; exit 1; }
{ echo "code $(git -C "$W" rev-parse HEAD)"; echo "built $(cat "$B/built_commit.txt")"; } > "$R/code_$(date +%H%M%S).txt"

stop_group() {  # $1 = pgid
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}

one() {  # $1 = 판 이름(폴더), $2 = 충돌 검사 true|false, $3 = mover 방식(person 또는 빈 값)
  out=$R/$1
  mkdir -p "$out"
  cd "$out" || return 1
  t0=$(date +%s)
  echo "[$1] start $(date -Is) fixed_line_collision_check=$2 mover=${3:-none} domain=$DOMAIN" | tee "$out/run_meta.txt"
  setsid timeout -s INT -k 60 15m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      fleet_params_file:="$P" end_after_clean_laps:=1 cleaner_follow_wall:=true \
      fixed_line_collision_check:="$2" result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  extra=""
  [ "$2" = true ] && extra="/pode3/local_costmap/costmap /pode3/local_costmap/published_footprint"
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state /pode3/FollowWall/state /pode3/cmd_vel \
      /pode3/sim/truth /pode3/odom /pode3/amcl_pose /pode3/is_rotating_to_heading \
      /pode3/scan /pode3/plan /pode3/received_global_plan /pode3/tf /pode3/tf_static /tf /tf_static \
      $extra > "$out/bag.log" 2>&1 &
  bpid=$!
  mpid=""
  if [ -n "$3" ]; then
    setsid python3 "$MOVER" --mode "$3" --out "$out" > "$out/ref_mover.log" 2>&1 &
    mpid=$!
  fi
  # 메모리: 10 s마다 MemAvailable(MB)과 gz sim RSS 합(MB). 1500 MB 밑이면 판을 멈춘다
  echo "# t_s mem_available_mb gz_rss_mb load1" > "$out/mem.txt"
  while kill -0 $lpid 2>/dev/null; do
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
    echo "$(( $(date +%s) - t0 )) $avail $rss $(cut -d' ' -f1 /proc/loadavg)" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$1] MEMSTOP MemAvailable ${avail} MB at $(( $(date +%s) - t0 ))s" | tee -a "$out/run_meta.txt"
      touch "$out/MEMSTOP"
      stop_group $lpid
      break
    fi
    sleep 10
  done
  wait $lpid; rc=$?
  echo "[$1] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  if [ -n "$mpid" ]; then stop_group $mpid; fi
  stop_group $bpid
  stop_group $lpid
  sleep 3
  ps -eo pid,pgid,args | grep -E "gz sim|ros2 launch|ros2 bag|controller_server|component_container|parameter_bridge" \
    | grep -v grep | grep -v MPPI_TUNE >> "$out/leftover_ps.txt"
  ls "$out" >> "$out/run_meta.txt"
}

missing=""
for n in "$@"; do
  name=$(folder "$n")
  case $n in
    c1|c2) cc=true;  mover=person;;
    c3|c4) cc=true;  mover="";;
    b*)    cc=false; mover="";;
  esac
  kept=0
  for try in 0 1 2; do
    one "$name" "$cc" "$mover"
    # 판정은 rtf.py의 끝 코드(반올림하지 않은 값이 0.9 이상이면 0)로 한다
    line=$(python3 "$HERE/rtf.py" "$R/$name" 2>> "$R/rtf.err"); ok=$?
    echo "$name try $try | $line | $(grep 'launch exit' "$R/$name/run_meta.txt")" | tee -a "$R/rtf_runs.txt"
    if [ "$ok" = 0 ]; then kept=1; break; fi
    echo "$name try $try DISCARDED (rtf below 0.9 or not measured)" | tee -a "$R/rtf_runs.txt"
    mv "$R/$name" "$R/$name.discard_$(date +%H%M%S)"
  done
  if [ "$kept" = 0 ]; then
    missing="$missing $name"
    echo "$name NO VALID RUN after 3 tries" | tee -a "$R/rtf_runs.txt"
  fi
done
if [ -n "$missing" ]; then
  echo "finished with no valid run for:$missing $(date -Is)"; exit 3
fi
echo "all done $(date -Is)"
