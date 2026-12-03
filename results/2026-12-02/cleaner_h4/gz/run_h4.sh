#!/usr/bin/env bash
# H4(청소 비키기 띠를 실제 Nav2 경로로) Gazebo 판: 끔 · 켬을 번갈아, 한 번에 하나, headless.
#   run_h4.sh full 1 6      # 1~6판(끔, 켬, 끔, 켬, ...)을 끝까지: 출고 8건 + 첫 CLEAN_LAP_DONE 뒤 20 s, 한도 25분
#   run_h4.sh short 7 10    # 7~10판을 시뮬 245 s에서 끝낸다(만남 구간만)
#   ONLY=on run_h4.sh short 8 16   # 그 가운데 켬(짝수) 판만. ONLY=off면 끔(홀수) 판만
# 운반 pode1 · pode2 + 청소 pode3, keeper 기본 켬, FollowWall 끔. 홀수 판 = 끔, 짝수 판 = 켬.
# 빌드는 하나(W)이고 끔 · 켬은 관제 파라미터 파일(clean_band_from_plan)만 다르다. 로봇은 두 조건 모두 경로를 보고한다.
KIND=${1:-full}; FIRST=${2:-1}; LAST=${3:-6}
R=${H4_OUT:-$HOME/ros2camp/podedrive_ws/cleaner_h4_2026-12-02}   # bag과 판 폴더(저장소 밖)
LOCKD=${H4_LOCK-$HOME/ros2camp/.heavy_run.lock}   # 같이 쓰는 무거운 작업 잠금 폴더. 비우면 잠그지 않는다
W=$HOME/ros2camp/wt/pd-cleaner-h4-ws
HERE=$(cd "$(dirname "$0")" && pwd)
STOP_S=245
mkdir -p "$R"; rm -f "$R/$KIND.done"
HAVE_LOCK=0
unlock() { [ "$HAVE_LOCK" = 1 ] && rm -rf "$LOCKD"; HAVE_LOCK=0; }
trap 'unlock; touch "$R/$KIND.done"' EXIT
trap 'exit 130' INT TERM

others() {  # 남이 쥔 잠금 폴더와 돌고 있는 gz sim
  ls -d "$(dirname "$LOCKD")"/.heavy_run.lock* 2>/dev/null | grep -vx "$LOCKD"
  pgrep -af "gz sim" | grep -v pgrep
}

lock() {  # 잠금을 잡고, 다른 gz sim이나 남의 잠금이 있으면 놓고 기다린다(많아야 8시간)
  [ -z "$LOCKD" ] && return 0
  for i in $(seq 480); do
    if mkdir "$LOCKD" 2>/dev/null; then
      HAVE_LOCK=1
      echo "cleaner_h4 $$ $1 $(date -Is)" > "$LOCKD/owner"
      busy=$(others)
      [ -z "$busy" ] && return 0
      unlock
    else
      busy="lock held by $(cat "$LOCKD/owner" 2>/dev/null)"
    fi
    [ $(( i % 10 )) -eq 1 ] && echo "[$1] waits $(date +%T): $(echo "$busy" | head -n 2 | cut -c1-100 | tr '\n' ' ')"
    sleep 60
  done
  echo "[$1] no lock, stop"; return 1
}
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$W/install/local_setup.bash"
export ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=cleaner_h4
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS

stop_group() {  # $1 = pgid
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}

one() {  # $1 = 번호, $2 = off|on
  out=$R/$1_$2
  rm -rf "$out"; mkdir -p "$out"
  cd "$out" || return 1
  t0=$(date +%s)
  echo "[$1_$2] start $(date -Is) $KIND" | tee "$out/run_meta.txt"
  python3 -c "import fleet_core, fleet_core.common.params as p; print('fleet_core', fleet_core.__file__, 'clean_band_from_plan', p.load_params('$HERE/fleet_params_h4_$2.yaml').clean_band_from_plan)" \
      | tee -a "$out/run_meta.txt"
  setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      cleaner_follow_wall:=false fleet_params_file:="$HERE/fleet_params_h4_$2.yaml" \
      result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state \
      /pode1/move_plan /pode2/move_plan /pode3/move_plan \
      /pode1/plan_kept /pode2/plan_kept /pode1/plan /pode2/plan \
      /pode1/global_costmap/costmap /pode2/global_costmap/costmap \
      /pode1/global_costmap/costmap_updates /pode2/global_costmap/costmap_updates \
      /pode1/scan /pode2/scan /pode3/scan /tf /tf_static \
      /pode1/tf /pode2/tf /pode3/tf /pode1/tf_static /pode2/tf_static /pode3/tf_static \
      /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth \
      /pode1/amcl_pose /pode2/amcl_pose /pode3/amcl_pose \
      /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel > "$out/bag.log" 2>&1 &
  bpid=$!
  echo "# t_s mem_available_mb" > "$out/mem.txt"
  done_at=
  while kill -0 $lpid 2>/dev/null; do
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    echo "$(( $(date +%s) - t0 )) $avail" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$1_$2] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"
      stop_group $lpid; break
    fi
    f=$out/fleet_record.jsonl
    if [ "$KIND" = short ]; then
      now=$(tail -n 1 "$f" 2>/dev/null | sed -n 's/^{"t": \([0-9]*\).*/\1/p')
      if [ -n "$now" ] && [ "$now" -ge "$STOP_S" ]; then
        echo "[$1_$2] stop at sim $now s" | tee -a "$out/run_meta.txt"
        stop_group $lpid; break
      fi
    elif [ -e "$f" ]; then
      ships=$(grep -c '"status": "SHIPPED"' "$f"); lap=$(grep -c '"code": "CLEAN_LAP_DONE"' "$f")
      if [ "$ships" -ge 8 ] && [ "$lap" -ge 1 ]; then
        [ -z "$done_at" ] && done_at=$(date +%s)
        if [ $(( $(date +%s) - done_at )) -ge 20 ]; then
          echo "[$1_$2] stop: ships $ships, laps $lap" | tee -a "$out/run_meta.txt"
          stop_group $lpid; break
        fi
      fi
    fi
    sleep 2
  done
  wait $lpid; rc=$?
  echo "[$1_$2] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
  sleep 5
}

for n in $(seq "$FIRST" "$LAST"); do
  if [ $(( n % 2 )) -eq 1 ]; then c=off; else c=on; fi
  [ -n "$ONLY" ] && [ "$ONLY" != "$c" ] && continue
  lock "${n}_$c" || exit 3
  one "$n" "$c"
  unlock
done
echo "$KIND $FIRST..$LAST done $(date -Is)"
