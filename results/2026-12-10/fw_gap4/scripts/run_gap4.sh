#!/usr/bin/env bash
# 12-10 FollowWall 목표 틈 비교 Gazebo 판(계획서 docs/follow_wall_gap4_plan_2026-12-10.md 4 · 5절), headless.
# 칸 O(지금 목표 3 cm, 띠 2~4 cm)와 N(새 목표 4 cm, 띠 3~5 cm)을 O N N O O N N O O N 순서로 돈다.
# --corner: 계획서 8절 판. 칸 O(모서리 0)와 N2(새 목표 4 cm + 벽-벽 안쪽 모서리 원호 0.12 m)를
#   O N2 N2 O O N2 N2 O O N2 순서로, 기준은 criteria_gap4_corner.json(8.4절), 기본 폴더 ~/gz_runs/fw_gap4_corner_1211.
# 두 칸 모두 청소 로봇 혼자, FollowWall + amcl 후보, 라이다 근거리 필터 켬. 다른 것은 같다.
# 사용: run_gap4.sh [--corner] [번호...]  (번호 1~10, 비면 모두). B · R · DOMAIN(기본 44)을 바꿀 수 있다.
# 잠금 둘(무거운 작업, gz.lock)을 비어 있을 때만 잡고(-n), 판을 다 돌 때까지 쥔다.
# 판마다 실시간 비가 0.9 밑이면 그 판을 <이름>.discard_<시각>으로 옮기고 다시 돈다(두 번까지, 세 번째도 못 채우면 멈춤).
# 접촉이나 메모리 멈춤이 난 판은 실시간 비와 상관없이 남긴다.
# 판마다 analyze_gap4.py로 셈해 analysis.jsonl에 더하고, 5.4절 일찍 멈춤 규칙을 본다.
# 기준 값(메모리 하한, 감시 간격, 판 상한, 실시간 비 재시도, 칸 틈)은 커밋한 criteria_gap4.json에서만 읽는다.
#   그 파일이 HEAD와 다르거나 감시 · 기준 환경 변수가 있으면 판을 시작하지 않는다. 쓴 값은 판 기록에 남긴다
# 감시(watch_run.sh)가 죽으면 그 판을 멈추고(WATCHSTOP) 남은 판을 그만둔다.
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
HEAVY=${HEAVY:-$HOME/ros2camp/.heavy_run.lock}
GZLOCK=${GZLOCK:-$HOME/ros2camp/academy_1207_pm/gz.lock}
B=${B:-$HOME/gg_build/fw-gap4-1210}
# 도메인 44: pc/central 시험의 57 ~ 66, 다른 창의 31 ~ 36 · 39 · 41 · 43 · 100 ~ 125, 메인 Gazebo 85 · 86 · 94 · 95 밖
DOMAIN=${DOMAIN:-44}
SCEN=$HERE/gz_v7_cleaner_solo.yaml
if [ "$1" = --corner ]; then
  shift
  ORDER=(O N2 N2 O O N2 N2 O O N2)
  CRIT=$HERE/criteria_gap4_corner.json
  AN=(python3 "$HERE/analyze_gap4.py" --corner)
  R=${R:-$HOME/gz_runs/fw_gap4_corner_1211}
else
  ORDER=(O N N O O N N O O N)
  CRIT=$HERE/criteria_gap4.json
  AN=(python3 "$HERE/analyze_gap4.py")
  R=${R:-$HOME/gz_runs/fw_gap4_1210}
fi
lpid=""; bpid=""
# shellcheck source=run_lib.sh
source "$HERE/run_lib.sh"
on_signal() { stop_group "$bpid"; stop_group "$lpid"; exit 130; }
trap on_signal INT TERM

picks=("$@")
[ ${#picks[@]} -gt 0 ] || picks=(1 2 3 4 5 6 7 8 9 10)
for n in "${picks[@]}"; do
  [[ $n =~ ^([1-9]|10)$ ]] || { echo "bad run number: $n"; exit 2; }
  [ ! -e "$R/${n}_${ORDER[$((n - 1))]}" ] || { echo "run folder exists, not overwriting: $R/${n}_${ORDER[$((n - 1))]}"; exit 2; }
done
# 앞선 호출이 모두 멈췄으면(감시 죽음, 남은 무리, 기준 바뀜) 새 판을 시작하지 않는다
refuse_if_stopped "$R" || exit 2
# 기준: 커밋한 파일 값만. 다르게 주어지면 판을 시작하지 않는다.
# 감시 · 판 스크립트는 HEAD에서 꺼낸 사본을 읽고, 판정 도구는 스스로 HEAD와 대조한다
refuse_overrides || exit 2
mkdir -p "$R"
CRIT_SNAP=$R/criteria_used_$(date +%H%M%S).json
snapshot_criteria "$W" "$CRIT" "$CRIT_SNAP" || exit 2
read_criteria "$CRIT_SNAP" || { echo "cannot read criteria from $CRIT_SNAP"; exit 2; }
# 판 순서는 기준 파일의 것과 같아야 한다(12-10 파일은 order 키가 없어 5.2절 순서)
[ "${ORDER[*]}" = "$C_ORDER" ] || { echo "run order ${ORDER[*]} differs from the criteria order $C_ORDER"; exit 2; }
CRIT_LINE="criteria $(basename "$CRIT") sha256 $CRIT_SHA: mem_min_mb $C_MEM_MIN_MB, watch_interval_s $C_WATCH_INTERVAL_S, run_timeout_min $C_RUN_TIMEOUT_MIN, rtf_retries $C_RTF_RETRIES, gap O $C_GAP_O $C_CELL_N $C_GAP_N, corner O $C_CORNER_O $C_CELL_N $C_CORNER_N"
echo "$CRIT_LINE"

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
# 다른 gz sim이 돌면 겹치지 않게 물러난다(명령 줄이 gz sim으로 시작하는 프로세스만). 시작 때와 판마다 본다.
# 집 PC 두 칸(사용자 12-11 19시)으로 돌 때(ALLOW_OTHER_GZ=1)는 이 판의 GZ_PARTITION(fleet_gz_$DOMAIN)에 있는
# gz sim만 센다: 다른 창의 판(다른 도메인 · 파티션)은 지나가고, 이 판 스크립트가 남긴 gz sim은 그대로 막는다.
# 환경을 읽지 못한 살아 있는 gz sim은 막는 쪽으로 센다(사이에 끝난 프로세스는 세지 않는다).
gz_running() {
  local p env
  for p in $(pgrep -f "^(ruby [^ ]*)?gz sim"); do
    [ "${ALLOW_OTHER_GZ:-0}" = 1 ] || return 0
    if env=$(tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null); then
      grep -qx "GZ_PARTITION=fleet_gz_$DOMAIN" <<< "$env" && return 0
    elif [ -d "/proc/$p" ]; then
      return 0
    fi
  done
  return 1
}
if gz_running; then echo "gz sim already running; abort"; exit 1; fi

mkdir -p "$R"
set +u
# 학원 PC · 집 PC의 겹쳐 쓰는 설치(env_gap4.sh, run_lib.sh가 source)
source_deps || { echo "cannot source the ROS environment"; exit 1; }
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=fleet_gz_$DOMAIN GZ_IP=127.0.0.1
[ -e /dev/dxg ] && export GALLIUM_DRIVER=d3d12  # WSL(집 PC): GPU를 d3d12로(사용자 12-11 19시 "GPU를 최대한")
echo "render GALLIUM_DRIVER=${GALLIUM_DRIVER:-} allow_other_gz=${ALLOW_OTHER_GZ:-0} heavy=$HEAVY gz=$GZLOCK"
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS LIBGL_ALWAYS_SOFTWARE
[ "$(cat "$B/built_commit.txt")" = "$(rgit "$W" rev-parse HEAD)" ] && [ ! -s "$B/built_dirty.txt" ] \
  || { echo "build $B is not HEAD $(rgit "$W" rev-parse --short HEAD) (or was dirty); rebuild first"; exit 1; }
{ echo "code $(rgit "$W" rev-parse HEAD)"; echo "built $(cat "$B/built_commit.txt")"; echo "$CRIT_LINE"; } > "$R/code_$(date +%H%M%S).txt"

one() {  # $1 = 판 폴더 이름, $2 = 칸(O | N · N2)
  out=$R/$1
  mkdir -p "$out"
  cd "$out" || return 1
  # 관제 설정: 기본 파일에서 clean_edge_every 1, 판정 칸은 clean_edge_gap_m 0.04(N2는 모서리 원호 0.12도)
  gap=$C_GAP_O; corner=$C_CORNER_O; opts="amcl"
  [ "$2" = "$C_CELL_N" ] && { gap=$C_GAP_N; corner=$C_CORNER_N; opts="amcl gap4"; }
  sed -e 's/^clean_edge_every: 0 /clean_edge_every: 1 /' -e "s/^clean_edge_gap_m: 0.03 /clean_edge_gap_m: $gap /" \
    -e "s/^clean_edge_corner_radius_m: 0 /clean_edge_corner_radius_m: $corner /" \
    "$W/pc/fleet_core/fleet_core/data/fleet_params.yaml" > "$out/fleet_params.yaml"
  grep -q '^clean_edge_every: 1 ' "$out/fleet_params.yaml" && grep -q "^clean_edge_gap_m: $gap " "$out/fleet_params.yaml" \
    && grep -qF "clean_edge_corner_radius_m: $corner " "$out/fleet_params.yaml" \
    || { echo "[$1] params copy failed"; return 1; }
  t0=$(date +%s)
  args=(layout:=v7 scenario:="$SCEN" sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none
        fleet_record:=true fleet_params_file:="$out/fleet_params.yaml" end_after_clean_laps:=1
        cleaner_follow_wall:=true fixed_line_collision_check:=false cleaner_follow_wall_options:="$opts"
        lidar_near_filter:=true result_dir:="$out")
  echo "[$1] start $(date -Is) cell=$2 domain=$DOMAIN args: ${args[*]}" | tee "$out/run_meta.txt"
  echo "[$1] $CRIT_LINE" >> "$out/run_meta.txt"
  setsid timeout -s INT -k 60 "${C_RUN_TIMEOUT_MIN}m" ros2 launch fleet_gz_sim gz.launch.py "${args[@]}" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode3/state /pode3/FollowWall/state /pode3/cmd_vel /pode3/sim/truth /pode3/odom \
      /pode3/amcl_pose /pode3/is_rotating_to_heading /pode3/scan /pode3/scan_gz /pode3/plan \
      /pode3/received_global_plan /pode3/tf /pode3/tf_static /tf /tf_static > "$out/bag.log" 2>&1 &
  bpid=$!
  # 판 도중 감시: 메모리 안전장치(기준 파일의 간격 · 하한), GPU 한 번, 칸 설정 값 읽기(백그라운드).
  # 감시가 죽으면 guard_run이 판을 멈추고 WATCHSTOP을 남긴다
  watch_dead=0
  guard_run "$HERE/watch_run.sh" "$lpid" "$out" "$t0" "$1" "$C_WATCH_INTERVAL_S" "$C_MEM_MIN_MB" || watch_dead=1
  wait $lpid; rc=$?
  echo "[$1] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  # 무리가 정말 없어졌는지 본다. 남으면 다음 판을 시작하지 않는다
  left=""
  stop_group "$bpid" || left="$left bag"
  stop_group "$lpid" || left="$left launch"
  sleep 3
  ps -eo pid,pgid,args | grep -E "gz sim|ros2 launch|ros2 bag|controller_server|component_container|parameter_bridge|lidar_near" \
    | grep -v grep >> "$out/leftover_ps.txt"
  cd "$R" || return 1
  [ -z "$left" ] || { echo "[$1] LEFTOVER groups still alive after KILL:$left" | tee -a "$out/run_meta.txt"; return 8; }
  [ $watch_dead = 0 ] || return 7
}

# 판정 파일은 비어 있어도 만든다(첫 판부터 멈춰도 judge가 못 채움을 낸다)
touch "$R/analysis.jsonl"
stop_all() {  # $1 = 까닭. 다음 호출도 새 판을 시작하지 않게 표시를 남기고 끝낸다
  echo "STOP all: $1 $(date -Is)" | tee -a "$R/runs.txt"
  mark_stop "$R" "$1"
  finish 6
}
finish() {  # $1 = 끝 코드. 어느 길로 끝나든 판정을 다시 쓴다
  "${AN[@]}" judge "$R/analysis.jsonl" > "$R/judge.json" 2>> "$R/analyze.err"
  echo "all done rc $1 $(date -Is)" | tee -a "$R/runs.txt"
  exit "$1"
}
# 앞선 호출의 일찍 멈춤을 이어받는다: 접촉 등으로 모두 멈췄으면 새 판을 시작하지 않는다
skip_o=0
prev=$("${AN[@]}" stop "$R/analysis.jsonl") || { echo "cannot read $R/analysis.jsonl; stop"; finish 3; }
case $prev in
  all) echo "earlier runs stopped all (5.4); not starting new runs"; finish 3 ;;
  O) skip_o=1 ;;
esac
for n in "${picks[@]}"; do
  cell=${ORDER[$((n - 1))]}
  name=${n}_$cell
  if [ "$cell" = O ] && [ $skip_o = 1 ]; then echo "$name skipped: O cell stopped (5.4)" | tee -a "$R/runs.txt"; continue; fi
  kept=0
  for try in $(seq 0 "$C_RTF_RETRIES"); do
    # 판마다: 기준 파일이 시작 때와 같고, 다른 gz sim이 없어야 시작한다
    criteria_unchanged "$W" "$CRIT" "$CRIT_SHA" || stop_all "criteria file changed before $name"
    if gz_running; then stop_all "gz sim running before $name"; fi
    one "$name" "$cell"; orc=$?
    [ "$orc" != 8 ] || stop_all "leftover process groups after $name"
    row=$("${AN[@]}" run "$R/$name" 2>> "$R/analyze.err")
    # 셈이 깨지면 판을 더 돌지 않는다(같은 판을 버리고 다시 돌지 않게)
    [ -n "$row" ] || { echo "$name ANALYZE FAILED, stopping (see analyze.err) $(date -Is)" | tee -a "$R/runs.txt"; finish 4; }
    rtf=$(python3 -c 'import json,sys; r=json.loads(sys.argv[1]); print(r.get("rtf"))' "$row" 2>/dev/null)
    # 셈에 쓴 기준이 시작 때 사본과 같아야 한다
    rsha=$(python3 -c 'import json,sys; print(json.loads(sys.argv[1]).get("criteria_sha256"))' "$row" 2>/dev/null)
    [ "$rsha" = "$CRIT_SHA" ] || stop_all "analysis of $name used other criteria ($rsha)"
    echo "$name try $try rtf $rtf | $(grep 'launch exit' "$R/$name/run_meta.txt")" | tee -a "$R/runs.txt"
    # 접촉 · 메모리 멈춤 · 감시 멈춤 판은 실시간 비가 낮아도 버리지 않는다
    if [ "$("${AN[@]}" disposition "$row")" = keep ]; then
      echo "$row" >> "$R/analysis.jsonl"; kept=1; break
    fi
    # 감시 없이 돈 판은 버리지 않는다(위에서 keep). 여기 오면 안 되지만, 와도 다시 돌지 않는다
    [ "$orc" != 7 ] || stop_all "$name WATCHSTOP but not kept"
    echo "$name try $try DISCARDED (rtf below the criteria or not measured)" | tee -a "$R/runs.txt"
    mv "$R/$name" "$R/$name.discard_$(date +%H%M%S)"
  done
  # 세 번 모두 실시간 비를 못 채우면 PC 문제로 보고 멈춘다(판 수가 모자라 판정은 못 채움)
  [ $kept = 1 ] || { echo "$name NO VALID RUN after $((C_RTF_RETRIES + 1)) tries, stopping $(date -Is)" | tee -a "$R/runs.txt"; finish 5; }
  # 감시가 죽은 판 뒤에는 남은 판을 돌지 않는다
  [ "$orc" != 7 ] || stop_all "watcher died in $name (WATCHSTOP)"
  verdict=$("${AN[@]}" stop "$R/analysis.jsonl") \
    || { echo "STOP: cannot read analysis.jsonl after $name" | tee -a "$R/runs.txt"; finish 4; }
  case $verdict in
    all) echo "STOP all after $name (5.4) $(date -Is)" | tee -a "$R/runs.txt"; break ;;
    O) [ $skip_o = 1 ] || echo "STOP O cell after $name (5.4) $(date -Is)" | tee -a "$R/runs.txt"; skip_o=1 ;;
  esac
done
finish 0
