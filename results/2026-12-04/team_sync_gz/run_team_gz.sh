#!/usr/bin/env bash
# 팀 브랜치 feat/sync-pode-drive-2026-12-04(4b139357) 관제 · Pode · 가짜 로봇 + 개인 저장소 ae89155d의 fleet_gz_sim.
# 운반 pode1 · pode2 + 청소 pode3, v7, 시나리오 gz_v7, 도킹 대역, headless, 관제 기록 켬. 한 번에 하나.
#   bash run_team_gz.sh                 # 한 판(실시간 비 0.9 밑이면 discard_1로 남기고 끝)
#   NEED=1 TRIES=3 bash run_team_gz.sh  # 쓸 판 하나를 모을 때까지 많아야 3번
# 판 끝 = 출고 8건 + 첫 CLEAN_LAP_DONE 뒤 20 s, 한도 25분(timeout). 원본: 개인 저장소 exp/gz-cleaner-baseline-2026-12-03 run_base.sh
# 판마다 ~/ros2camp/.heavy_run.lock을 잡고, 남의 잠금이나 다른 gz sim이 있으면 놓고 기다린다(많아야 8시간).
# 판마다 ~/ros2camp/.heavy_run.lock을 잡고, 남의 잠금이나 다른 gz sim이 있으면 놓고 기다린다.
NEED=${NEED:-1}; TRIES=${TRIES:-1}
R=${GZ_OUT:-$HOME/gz_runs/team_sync_1204_gz}   # bag과 판 폴더
LOCKD=$HOME/ros2camp/.heavy_run.lock
B=/home/ane/ros2camp/wt/team-sync-1204-gz
mkdir -p "$R"; rm -f "$R/all.done"
HAVE_LOCK=0
lpid=""; bpid=""
unlock() { [ "$HAVE_LOCK" = 1 ] && { rm -f "$LOCKD/owner"; rmdir "$LOCKD" 2>/dev/null; }; HAVE_LOCK=0; }
stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
trap 'unlock; touch "$R/all.done"' EXIT
trap 'stop_group "$bpid"; stop_group "$lpid"; exit 130' INT TERM

others() {  # 남이 쥔 잠금 폴더와 돌고 있는 gz sim
  ls -d "$(dirname "$LOCKD")"/.heavy_run.lock* 2>/dev/null | grep -vx "$LOCKD"
  pgrep -af "gz sim" | grep -v pgrep
}

lock() {  # 많아야 8시간 기다린다
  for i in $(seq 480); do
    if mkdir "$LOCKD" 2>/dev/null; then
      HAVE_LOCK=1
      echo "team_sync_1204_gz pid=$$ date=$(date -Is) script=$0 run=$1" > "$LOCKD/owner"
      busy=$(others)
      [ -z "$busy" ] && return 0
      unlock
    else
      busy="lock held by $(cat "$LOCKD/owner" 2>/dev/null)"
    fi
    [ $(( i % 10 )) -eq 1 ] && echo "[$1] waits $(date +%T): $(echo "$busy" | head -n 2 | cut -c1-120 | tr '\n' ' ')"
    sleep 60
  done
  echo "[$1] no lock, stop"; return 1
}

source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=${GZ_DOMAIN:-66} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=team_sync_1204_gz
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS

one() {  # $1 = 판 폴더 이름
  out=$R/$1
  [ ! -e "$out" ] || { echo "[$1] folder exists, not overwriting"; return 1; }
  mkdir -p "$out"; cd "$out" || return 1
  t0=$(date +%s)
  echo "[$1] start $(date -Is)" | tee "$out/run_meta.txt"
  python3 -c "import fleet_core, fleet_core.common.params as p; q = p.FleetParams(); print('fleet_core', fleet_core.__file__, 'clean_band_from_plan default', q.clean_band_from_plan)" \
      | tee -a "$out/run_meta.txt"
  setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      cleaner_follow_wall:=false result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state \
      /pode1/move_plan /pode2/move_plan /pode3/move_plan \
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
      echo "[$1] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"
      stop_group $lpid; break
    fi
    f=$out/fleet_record.jsonl
    if [ -e "$f" ]; then
      ships=$(grep -c '"status": "SHIPPED"' "$f"); lap=$(grep -c '"code": "CLEAN_LAP_DONE"' "$f")
      if [ "$ships" -ge 8 ] && [ "$lap" -ge 1 ]; then
        if [ -z "$done_at" ]; then
          done_at=$(date +%s)
          echo "[$1] reached: ships $ships, laps $lap after $(( done_at - t0 ))s" | tee -a "$out/run_meta.txt"
        fi
        if [ $(( $(date +%s) - done_at )) -ge 20 ]; then
          echo "[$1] stop: ships $ships, laps $lap" | tee -a "$out/run_meta.txt"
          stop_group $lpid; break
        fi
      fi
    fi
    sleep 2
  done
  wait $lpid; rc=$?
  echo "[$1] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
  lpid=""; bpid=""
  sleep 5
}

# 같은 출력 폴더에는 배치 하나만(남은 try_ 정리와 시도 번호 셈이 겹치지 않게)
exec 9> "$R/.batch.lock"
flock -n 9 || { echo "another batch runs on $R"; exit 5; }
count() { find "$R" -maxdepth 1 -mindepth 1 -type d -regex ".*/\($1\)_[0-9]+" | wc -l; }
for d in $(find "$R" -maxdepth 1 -mindepth 1 -type d -regex '.*/try_[0-9]+'); do
  mv "$d" "$R/aborted_${d##*_}"; echo "[$(basename "$d")] left from a stopped batch -> aborted_${d##*_}" | tee -a "$R/runs.txt"
done
good=$(count run)
tried=$(find "$R" -maxdepth 1 -mindepth 1 -type d -regex '.*/\(run\|discard\|nocheck\|aborted\)_[0-9]+' \
        -printf '%f\n' | sed 's/.*_//' | sort -n | tail -n 1)
tried=${tried:-0}
while [ "$good" -lt "$NEED" ] && [ "$tried" -lt "$TRIES" ]; do
  tried=$(( tried + 1 ))
  name=try_$tried
  lock "$name" || exit 3
  one "$name" || { unlock; exit 4; }
  unlock
  rtf=$(python3 -c "import json; print(json.load(open('$R/$name/fleet_check.json'))['real_time_factor'])" 2>/dev/null)
  if python3 -c "import sys; sys.exit(0 if float('${rtf:-0}') >= 0.9 else 1)"; then
    good=$(( good + 1 )); mv "$R/$name" "$R/run_$tried"
    echo "[$name] real_time_factor $rtf -> run_$tried (good $good)" | tee -a "$R/runs.txt"
  elif [ -z "$rtf" ]; then
    mv "$R/$name" "$R/nocheck_$tried"
    echo "[$name] no real_time_factor (fleet_check.json missing) -> nocheck_$tried" | tee -a "$R/runs.txt"
  else
    mv "$R/$name" "$R/discard_$tried"
    echo "[$name] real_time_factor ${rtf:-none} < 0.9 -> discard_$tried" | tee -a "$R/runs.txt"
  fi
done
echo "done: $good good of $tried tries $(date -Is)" | tee -a "$R/runs.txt"
