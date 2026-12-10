#!/usr/bin/env bash
# 12-10 FollowWall 목표 틈 비교 Gazebo 판(계획서 docs/follow_wall_gap4_plan_2026-12-10.md 4 · 5절), headless.
# 칸 O(지금 목표 3 cm, 띠 2~4 cm)와 N(새 목표 4 cm, 띠 3~5 cm)을 O N N O O N N O O N 순서로 돈다.
# 두 칸 모두 청소 로봇 혼자, FollowWall + amcl 후보, 라이다 근거리 필터 켬. 다른 것은 같다.
# 사용: run_gap4.sh [번호...]  (번호 1~10, 비면 모두). 집 PC에서는 B · R · DOMAIN을 바꾼다.
# 잠금 둘(무거운 작업, gz.lock)을 비어 있을 때만 잡고(-n), 판을 다 돌 때까지 쥔다.
# 판마다 실시간 비가 0.9 밑이면 그 판을 <이름>.discard_<시각>으로 옮기고 다시 돈다(두 번까지, 세 번째도 못 채우면 멈춤).
# 접촉이나 메모리 멈춤이 난 판은 실시간 비와 상관없이 남긴다.
# 판마다 analyze_gap4.py로 셈해 analysis.jsonl에 더하고, 5.4절 일찍 멈춤 규칙을 본다.
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
HEAVY=${HEAVY:-$HOME/ros2camp/.heavy_run.lock}
GZLOCK=${GZLOCK:-$HOME/ros2camp/academy_1207_pm/gz.lock}
R=${R:-$HOME/gz_runs/fw_gap4_1210}
B=${B:-$HOME/gg_build/fw-gap4-1210}
DOMAIN=${DOMAIN:-61}
SCEN=$HERE/gz_v7_cleaner_solo.yaml
ORDER=(O N N O O N N O O N)
lpid=""; bpid=""
stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
on_signal() { stop_group "$bpid"; stop_group "$lpid"; exit 130; }
trap on_signal INT TERM

picks=("$@")
[ ${#picks[@]} -gt 0 ] || picks=(1 2 3 4 5 6 7 8 9 10)
for n in "${picks[@]}"; do
  [[ $n =~ ^([1-9]|10)$ ]] || { echo "bad run number: $n"; exit 2; }
  [ ! -e "$R/${n}_${ORDER[$((n - 1))]}" ] || { echo "run folder exists, not overwriting: $R/${n}_${ORDER[$((n - 1))]}"; exit 2; }
done

if [ "${LOCKS_INHERITED:-0}" = 1 ]; then
  # 부른 쪽(chain_gap4.sh)이 fd 8 · 7로 두 잠금을 이미 쥐고 있다. 같은 열린 파일이라 -n이 바로 된다
  # fd가 그 잠금 파일인지 먼저 본다(다른 파일이면 -n이 엉뚱한 잠금을 잡는다)
  [ "$(readlink -f /proc/$$/fd/8)" = "$(readlink -f "$HEAVY")" ] && [ "$(readlink -f /proc/$$/fd/7)" = "$(readlink -f "$GZLOCK")" ] \
    || { echo "LOCKS_INHERITED=1 but fd 8/7 are not $HEAVY / $GZLOCK"; exit 1; }
  { flock -n 8 && flock -n 7; } 2>/dev/null || { echo "LOCKS_INHERITED=1 but fd 8/7 do not hold the locks"; exit 1; }
else
  exec 8> "$HEAVY" || exit 1
  flock -n 8 || { echo "heavy lock busy: $HEAVY"; exit 1; }
  exec 7> "$GZLOCK" || exit 1
  flock -n 7 || { echo "gz lock busy: $GZLOCK"; exit 1; }
fi
# 다른 gz sim이 돌면 겹치지 않게 물러난다(명령 줄이 gz sim으로 시작하는 프로세스만)
if pgrep -f "^(ruby [^ ]*)?gz sim" > /dev/null; then echo "gz sim already running; abort"; exit 1; fi

mkdir -p "$R"
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=fleet_gz_$DOMAIN GZ_IP=127.0.0.1
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS LIBGL_ALWAYS_SOFTWARE
[ "$(cat "$B/built_commit.txt")" = "$(git -C "$W" rev-parse HEAD)" ] && [ ! -s "$B/built_dirty.txt" ] \
  || { echo "build $B is not HEAD $(git -C "$W" rev-parse --short HEAD) (or was dirty); rebuild first"; exit 1; }
{ echo "code $(git -C "$W" rev-parse HEAD)"; echo "built $(cat "$B/built_commit.txt")"; } > "$R/code_$(date +%H%M%S).txt"

one() {  # $1 = 판 폴더 이름, $2 = 칸(O|N)
  out=$R/$1
  mkdir -p "$out"
  cd "$out" || return 1
  # 관제 설정: 기본 파일에서 clean_edge_every 1, N 칸은 clean_edge_gap_m 0.04
  gap=0.03; opts="amcl"
  [ "$2" = N ] && { gap=0.04; opts="amcl gap4"; }
  sed -e 's/^clean_edge_every: 0 /clean_edge_every: 1 /' -e "s/^clean_edge_gap_m: 0.03 /clean_edge_gap_m: $gap /" \
    "$W/pc/fleet_core/fleet_core/data/fleet_params.yaml" > "$out/fleet_params.yaml"
  grep -q '^clean_edge_every: 1 ' "$out/fleet_params.yaml" && grep -q "^clean_edge_gap_m: $gap " "$out/fleet_params.yaml" \
    || { echo "[$1] params copy failed"; return 1; }
  t0=$(date +%s)
  args=(layout:=v7 scenario:="$SCEN" sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none
        fleet_record:=true fleet_params_file:="$out/fleet_params.yaml" end_after_clean_laps:=1
        cleaner_follow_wall:=true fixed_line_collision_check:=false cleaner_follow_wall_options:="$opts"
        lidar_near_filter:=true result_dir:="$out")
  echo "[$1] start $(date -Is) cell=$2 domain=$DOMAIN args: ${args[*]}" | tee "$out/run_meta.txt"
  setsid timeout -s INT -k 60 15m ros2 launch fleet_gz_sim gz.launch.py "${args[@]}" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode3/state /pode3/FollowWall/state /pode3/cmd_vel /pode3/sim/truth /pode3/odom \
      /pode3/amcl_pose /pode3/is_rotating_to_heading /pode3/scan /pode3/scan_gz /pode3/plan \
      /pode3/received_global_plan /pode3/tf /pode3/tf_static /tf /tf_static > "$out/bag.log" 2>&1 &
  bpid=$!
  # 메모리 안전장치: 10 s마다 MemAvailable(MB)과 gz sim RSS 합(MB). 1500 MB 밑이면 판을 멈춘다
  echo "# t_s mem_available_mb gz_rss_mb load1" > "$out/mem.txt"
  gpu_done=0; param_done=0
  while kill -0 $lpid 2>/dev/null; do
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
    el=$(( $(date +%s) - t0 ))
    echo "$el $avail $rss $(cut -d' ' -f1 /proc/loadavg)" >> "$out/mem.txt"
    # GPU를 쓰는지 한 번 남긴다(gz sim이 G 프로세스로 보여야 한다)
    if [ $gpu_done = 0 ] && [ $el -ge 60 ]; then nvidia-smi pmon -c 1 > "$out/gpu.txt" 2>&1; gpu_done=1; fi
    # 그 칸의 설정이 실제로 들어갔는지: FollowWall 목표 틈과 AMCL update_min_d를 읽어 둔다(읽힐 때까지 10 s마다)
    if [ $param_done = 0 ] && [ $el -ge 60 ]; then
      tg=$(timeout 20 ros2 param get --no-daemon /pode3/controller_server FollowWall.target_gap 2>&1 | tr '\n' ' ')
      um=$(timeout 20 ros2 param get --no-daemon /pode3/amcl update_min_d 2>&1 | tr '\n' ' ')
      printf 'target_gap %s\nupdate_min_d %s\n' "$tg" "$um" > "$out/params_live.txt"
      case "$tg" in *"Double value is"*) case "$um" in *"Double value is"*) param_done=1 ;; esac ;; esac
    fi
    if [ "$avail" -lt 1500 ]; then
      echo "[$1] MEMSTOP MemAvailable ${avail} MB at ${el}s" | tee -a "$out/run_meta.txt"
      touch "$out/MEMSTOP"
      stop_group $lpid
      break
    fi
    sleep 10
  done
  wait $lpid; rc=$?
  echo "[$1] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
  sleep 3
  ps -eo pid,pgid,args | grep -E "gz sim|ros2 launch|ros2 bag|controller_server|component_container|parameter_bridge|lidar_near" \
    | grep -v grep >> "$out/leftover_ps.txt"
  cd "$R" || return 1
}

# 판정 파일은 비어 있어도 만든다(첫 판부터 멈춰도 judge가 못 채움을 낸다)
touch "$R/analysis.jsonl"
finish() {  # $1 = 끝 코드. 어느 길로 끝나든 판정을 다시 쓴다
  python3 "$HERE/analyze_gap4.py" judge "$R/analysis.jsonl" > "$R/judge.json" 2>> "$R/analyze.err"
  echo "all done rc $1 $(date -Is)" | tee -a "$R/runs.txt"
  exit "$1"
}
# 앞선 호출의 일찍 멈춤을 이어받는다: 접촉 등으로 모두 멈췄으면 새 판을 시작하지 않는다
skip_o=0
prev=$(python3 "$HERE/analyze_gap4.py" stop "$R/analysis.jsonl") || { echo "cannot read $R/analysis.jsonl; stop"; finish 3; }
case $prev in
  all) echo "earlier runs stopped all (5.4); not starting new runs"; finish 3 ;;
  O) skip_o=1 ;;
esac
for n in "${picks[@]}"; do
  cell=${ORDER[$((n - 1))]}
  name=${n}_$cell
  if [ "$cell" = O ] && [ $skip_o = 1 ]; then echo "$name skipped: O cell stopped (5.4)" | tee -a "$R/runs.txt"; continue; fi
  kept=0
  for try in 0 1 2; do
    one "$name" "$cell"
    row=$(python3 "$HERE/analyze_gap4.py" run "$R/$name" 2>> "$R/analyze.err")
    # 셈이 깨지면 판을 더 돌지 않는다(같은 판을 버리고 다시 돌지 않게)
    [ -n "$row" ] || { echo "$name ANALYZE FAILED, stopping (see analyze.err) $(date -Is)" | tee -a "$R/runs.txt"; finish 4; }
    rtf=$(python3 -c 'import json,sys; r=json.loads(sys.argv[1]); print(r.get("rtf"))' "$row" 2>/dev/null)
    echo "$name try $try rtf $rtf | $(grep 'launch exit' "$R/$name/run_meta.txt")" | tee -a "$R/runs.txt"
    # 접촉 · 메모리 멈춤 판은 실시간 비가 낮아도 버리지 않는다
    if [ "$(python3 "$HERE/analyze_gap4.py" disposition "$row")" = keep ]; then
      echo "$row" >> "$R/analysis.jsonl"; kept=1; break
    fi
    echo "$name try $try DISCARDED (rtf below 0.9 or not measured)" | tee -a "$R/runs.txt"
    mv "$R/$name" "$R/$name.discard_$(date +%H%M%S)"
  done
  # 세 번 모두 실시간 비를 못 채우면 PC 문제로 보고 멈춘다(판 수가 모자라 판정은 못 채움)
  [ $kept = 1 ] || { echo "$name NO VALID RUN after 3 tries, stopping $(date -Is)" | tee -a "$R/runs.txt"; finish 5; }
  verdict=$(python3 "$HERE/analyze_gap4.py" stop "$R/analysis.jsonl") \
    || { echo "STOP: cannot read analysis.jsonl after $name" | tee -a "$R/runs.txt"; finish 4; }
  case $verdict in
    all) echo "STOP all after $name (5.4) $(date -Is)" | tee -a "$R/runs.txt"; break ;;
    O) [ $skip_o = 1 ] || echo "STOP O cell after $name (5.4) $(date -Is)" | tee -a "$R/runs.txt"; skip_o=1 ;;
  esac
done
finish 0
