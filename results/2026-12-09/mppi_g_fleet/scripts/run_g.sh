#!/usr/bin/env bash
# 운반 로봇 MPPI G 칸 대 RPP 칸 Gazebo 판(2026-12-09), 학원 PC(네이티브 Ubuntu 24.04)용, headless.
# 출처: a1207/g9b(681b6a04) results/2026-12-06/cleaner_yield_gz/scripts/run_yield.sh를 네이티브로 옮기고
# 장면 하나의 판 이름 차례 목록을 돌게 고쳤다(WSL mkdir 잠금 · GALLIUM_DRIVER · nav_overrides · 칸 관제 값은 뺐다).
# 사용: run_g.sh <장면> <판>...    판은 fleet8_g_1 꼴이거나 줄임 g1 · rpp1(장면 이름을 붙인다)
#   예: run_g.sh fleet8 g1 rpp1 rpp2 g2 g3 rpp3 rpp4 g4 g5 rpp5
#   판 폴더 $RUNS_DIR/<판 이름>. 이미 있는 판 폴더는 덮어쓰지 않는다(멈춤).
#   판마다 end_watch.py가 끝낸다(fleet8: CLEAN_LAPS_END와 출고 8건 뒤 3 s 또는 시뮬 900 s, d2: 출고 8건 뒤 3 s 또는 1800 s).
#   판 뒤 g_metrics.py --check: 버릴 판(실시간 비 < 0.98, 정상 끝 아님, MEMSTOP)은 <판>.discard_<월일>_<시각>_<시도>로 옮기고
#   같은 이름으로 다시 돈다(이름마다 세 번까지). g 칸 판에 접촉이 있으면 남은 판을 돌지 않고 멈춘다.
#   끝에서 이 장면의 버리지 않은 판을 모두 읽어 summary_<장면>.md · .csv · .jsonl과 judge_<장면>.md를 쓴다.
# 환경 변수
#   BUILD_DIR   colcon 폴더(기본 /home/ane/ros2camp/academy_1207_pm/ws_mppig). G 칸 launch 인자가 든 빌드다
#   PARAMS_SRC  관제 파라미터 원본(기본 이 저장소의 fleet_params.yaml). 장면 값만 바꾼 사본을 판 폴더에 둔다
#   RUNS_DIR    판 폴더 뿌리(기본 /home/ane/gz_runs/mppi_g_fleet_2026-12-09)
#   DOMAIN      ROS_DOMAIN_ID(기본 71). simenv.sh가 GZ_PARTITION · LOCALHOST를 정한다
#   CODE_SHA    run_meta에 적을 코드 SHA(비면 이 저장소 HEAD)
# 끝 코드: 0 모두 돎, 1 설정 · 분석 오류(G 안 돎 포함) 또는 precheck 실패, 2 사용법, 3 세 번 버린 이름이 있음,
#   4 조기 종료(g 칸 접촉, 또는 이 장면의 g 칸 10 s 멈춤 두 판째, 멈춤 판은 gstall_<장면>.txt에 남아 다시 띄워도 센다).
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)  # 저장소 뿌리(이 파일은 results/2026-12-09/mppi_g_fleet/scripts/)
ACAD=/home/ane/ros2camp/academy_1207_pm
B=${BUILD_DIR:-$ACAD/ws_mppig}
R=${RUNS_DIR:-/home/ane/gz_runs/mppi_g_fleet_2026-12-09}
DOMAIN=${DOMAIN:-71}
PARAMS_SRC=${PARAMS_SRC:-$W/pc/fleet_core/fleet_core/data/fleet_params.yaml}
PRECHECK=${PRECHECK:-$ACAD/precheck.sh}
SIMENV=${SIMENV:-$ACAD/simenv.sh}
HEAVY_LOCK=${HEAVY_LOCK:-/home/ane/ros2camp/.heavy_run.lock}
GZ_LOCK=${GZ_LOCK:-$ACAD/gz.lock}
BAG_TOPICS=(/central/events /pode1/state /pode2/state /pode3/state /pode1/sim/truth /pode2/sim/truth
            /pode3/sim/truth /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel)
PY=${PY:-python3}
lpid=""; bpid=""; wpid=""

# 메모리 안전장치(네이티브 사본): 사슬 표지 GZ_CHAIN이 있을 때만 판 앞 · 뒤에서 동작한다
. "$HERE/gz_guard_native.sh" || exit 1
stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
on_signal() {
  for g in $wpid $bpid $lpid; do stop_group "$g"; done
  gz_watch_stop
  exit 130
}
trap on_signal INT TERM

scenes_py() { "$PY" -c "import sys; sys.path.insert(0, '$HERE'); import scenes; $1"; }

# 판 이름 차례: $1 장면, 나머지 판(전체 이름 또는 g1 · rpp1). 한 줄에 하나. 틀리면 1
expand_names() {
  local scene=$1 t n; shift
  for t in "$@"; do
    case $t in
      g[0-9]*|rpp[0-9]*) n=${scene}_${t%%[0-9]*}_${t#"${t%%[0-9]*}"} ;;
      *) n=$t ;;
    esac
    scenes_py "s, _, _ = scenes.parse_run('$n'); assert s == '$scene'" 2>/dev/null \
      || { echo "bad run name for scene $scene: $t" >&2; return 1; }
    echo "$n"
  done
}

# ros2 launch 인자(한 줄에 하나): $1 장면 $2 칸
launch_argv() { scenes_py "print('\n'.join(scenes.launch_args('$1', '$2')))"; }

# 관제 파라미터 사본 $1: PARAMS_SRC에서 장면 $2의 값만 바꾼다(뒤 주석은 그대로). 원본에 없는 키는 더하지 않고 멈춘다
write_params() {
  local P=$1 key val want
  cp "$PARAMS_SRC" "$P" || return 1
  want=$(scenes_py "print('\n'.join(f'{k} {v}' for k, v in scenes.SCENES['$2'].params.items()))") \
    || { echo "params: bad scene $2"; return 1; }
  while read -r key val; do
    [ -n "$key" ] || continue
    grep -qE "^$key:" "$P" || { echo "params: $key not in $PARAMS_SRC"; return 1; }
    sed -i -E "s/^$key: [^ #]+( +#|$)/$key: $val\1/" "$P"
    grep -qE "^$key: $val( |$)" "$P" || { echo "params: $key not set to $val"; return 1; }
  done <<< "$want"
}

# 판 로그에 적을 환경: 메모리, GPU, 렌더링 변수(소프트웨어 렌더링 변수가 비었는지)
env_report() {
  local v
  echo "--- free -m"; free -m
  echo "--- nvidia-smi"; timeout 20 nvidia-smi --query-gpu=name,driver_version --format=csv 2>&1
  echo "--- render env"
  for v in LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER MESA_LOADER_DRIVER_OVERRIDE MESA_GL_VERSION_OVERRIDE \
           __GLX_VENDOR_LIBRARY_NAME __EGL_VENDOR_LIBRARY_FILENAMES LIBGL_DRIVERS_PATH OGRE_RTSHADER_SYSTEM; do
    echo "$v=${!v-(unset)}"
  done
}

# launch, bag, end_watch를 띄워 lpid · bpid · wpid에 둔다. $1 판 이름 $2 판 폴더 $3 관제 파라미터 $4 장면 $5 칸
start_run() {
  local n=$1 out=$2 P=$3 scene=$4 cell=$5 to args=()
  mapfile -t args < <(launch_argv "$scene" "$cell")
  to=$(scenes_py "print(scenes.SCENES['$scene'].launch_timeout)")
  setsid timeout -s INT -k 60 "$to" ros2 launch fleet_gz_sim gz.launch.py "${args[@]}" \
      fleet_params_file:="$P" result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap "${BAG_TOPICS[@]}" > "$out/bag.log" 2>&1 &
  bpid=$!
  setsid "$PY" "$HERE/end_watch.py" --run "$n" --out "$out" > "$out/end_watch.log" 2>&1 &
  wpid=$!
}

# 파라미터 하나: 값이 나올 때까지 세 번 묻는다(--no-daemon 조회는 발견을 놓칠 수 있다). rcl 경고 줄은 뺀다
param_get() {  # $1 노드 $2 이름
  local out i
  for i in 1 2 3; do
    out=$(timeout 25 ros2 param get --no-daemon --spin-time 3 --timeout 10 "$1" "$2" 2>&1 \
            | grep -v '\[rcl\]' | tr '\n' ' ' | sed 's/^ *//; s/ *$//')
    case $out in *"value is:"*|*"values are:"*) break ;; esac
    [ "$i" = 3 ] || sleep "${PARAM_PAUSE:-2}"
  done
  echo "$out"
}

# 판 끝: 배경 조회(param_report)를 PARAM_WAIT(기본 30) s까지 기다렸다가 결과를 run_meta에 붙인다
param_finish() {  # $1 조회 pid(비면 조회 안 함) $2 판 폴더
  local i
  [ -n "$1" ] || return 0
  for i in $(seq 1 "${PARAM_WAIT:-30}"); do kill -0 "$1" 2>/dev/null || break; sleep 1; done
  kill "$1" 2>/dev/null
  cat "$2/params.txt" >> "$2/run_meta.txt" 2>/dev/null
  return 0
}

# 판 시작 약 60 s 뒤 한 번(배경): 로봇마다 controller_plugins, g 칸이면 운반 로봇마다 settle 값을 적는다
param_report() {
  local scene=$1 cell=$2 r robots transports
  robots=$(scenes_py "print(' '.join(scenes.SCENES['$scene'].robots))")
  transports=$(scenes_py "print(' '.join(scenes.SCENES['$scene'].transports))")
  for r in $robots; do
    echo "param $r controller_plugins: $(param_get "/$r/controller_server" controller_plugins)"
  done
  [ "$cell" = g ] || return 0
  for r in $transports; do
    echo "param $r FollowPathMPPI_G.delay_comp_settle_enabled: $(param_get "/$r/controller_server" \
      FollowPathMPPI_G.delay_comp_settle_enabled)"
  done
}

# 판 앞: 1분 부하가 LOAD_MAX(기본 16) 밑으로 연달아 두 번 보일 때까지 기다린다
# (12-09 다른 세션 부하로 실시간 비가 떨어져 판을 버렸다. 12-07 같은 장면 판 시작 부하는 6 ~ 19)
load_wait() {  # $1 판 이름
  local l ok=0 said=""
  while [ "$ok" -lt 2 ]; do
    l=$(cut -d' ' -f1 "${LOADAVG:-/proc/loadavg}")
    if awk -v l="$l" -v m="${LOAD_MAX:-16}" 'BEGIN {exit !(l < m)}'; then
      ok=$((ok + 1))
    else
      ok=0
      [ -n "$said" ] || { echo "[$1] waiting for load1 < ${LOAD_MAX:-16} (now $l) $(date +%T)"; said=1; }
    fi
    [ "$ok" -ge 2 ] || sleep "${LOAD_PAUSE:-30}"
  done
  [ -z "$said" ] || echo "[$1] load1 $l, starting $(date +%T)"
}

# 판 하나. 0 돎, 1 설정 오류, 2 precheck 실패(사슬을 멈춘다)
one() {
  local n=$1 out=$R/$1 scene cell t0 el avail rss plog="" ppid_="" before after args=()
  load_wait "$n" | tee -a "$R/rtf_runs.txt"
  gz_guard_pre || { echo "[$n] memory guard: no run (see $GZ_GUARD_DIR/guard.log)"; return 1; }
  read -r scene cell < <(scenes_py "s, c, _ = scenes.parse_run('$n'); print(s, c)")
  mkdir -p "$out" || return 1
  "$PRECHECK" "$DOMAIN" > "$out/precheck.txt" 2>&1
  local prc=$?
  if [ $prc != 0 ]; then
    cat "$out/precheck.txt"
    mv "$out" "$out.precheck_fail_$(date +%m%d_%H%M%S)"
    gz_guard_post > /dev/null
    echo "[$n] precheck rc=$prc, stopping the chain"; return 2
  fi
  local P=$out/fleet_params.yaml
  write_params "$P" "$scene" || { echo "[$n] params copy failed"; gz_guard_post > /dev/null; return 1; }
  mapfile -t args < <(launch_argv "$scene" "$cell")
  t0=$(date +%s)
  echo "[$n] start $(date -Is) code=$CODE build=$B scene=$scene cell=$cell domain=$DOMAIN params_src=$PARAMS_SRC" \
    | tee "$out/run_meta.txt"
  { echo "launch: $(printf '%q ' "${args[@]}")"
    grep -E "^clean_max_laps:" "$P"
    echo "GZ_PARTITION=$GZ_PARTITION ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
    echo "--- precheck"; cat "$out/precheck.txt"
    env_report; } >> "$out/run_meta.txt"
  before=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' | wc -l)
  start_run "$n" "$out" "$P" "$scene" "$cell"
  # 메모리: 10 s마다 MemAvailable(MB), gz sim RSS 합(MB), load. 1500 MB 밑이면 판을 멈춘다(MEMSTOP)
  echo "# t_s mem_available_mb gz_rss_mb load1" > "$out/mem.txt"
  while kill -0 $lpid 2>/dev/null && kill -0 $wpid 2>/dev/null; do
    el=$(( $(date +%s) - t0 ))
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
    echo "$el $avail $rss $(cut -d' ' -f1 /proc/loadavg)" >> "$out/mem.txt"
    # 60 s마다 CPU를 많이 쓰는 프로세스(실시간 비가 떨어진 판의 까닭을 보려고, 기록만)
    [ $(( el % 60 )) -ge 10 ] || { echo "--- t=$el"; ps -eo pcpu,pid,comm --sort=-pcpu | sed -n '2,9p'; } >> "$out/top.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$n] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"; touch "$out/MEMSTOP"; break
    fi
    if [ -z "$plog" ] && [ "$el" -ge 60 ]; then
      plog=1; param_report "$scene" "$cell" > "$out/params.txt" 2>&1 &
      ppid_=$!
    fi
    sleep 10
  done
  param_finish "$ppid_" "$out"; ppid_=""
  echo "[$n] end after $(( $(date +%s) - t0 ))s $(date -Is) watch=$(tail -1 "$out/end_watch.jsonl" 2>/dev/null)" \
    | tee -a "$out/run_meta.txt"
  stop_group $wpid; stop_group $bpid; stop_group $lpid
  wpid=""; bpid=""; lpid=""
  sleep 3
  ps -eo pid,pgid,args | grep -E "gz sim|ros2 launch|ros2 bag|controller_server|component_container|parameter_bridge" \
    | grep -v grep >> "$out/leftover_ps.txt"
  after=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' | wc -l)
  [ "$after" -gt "$before" ] && touch "$out/MEMSTOP"  # 감시자가 이 판을 멈췄다
  gz_guard_post || echo "[$n] memory guard: cleanup after the run failed (STOP set)"
  return 0
}

metrics() { "$PY" "$HERE/g_metrics.py" "$@"; }

names_free() {
  local n dup
  dup=$(printf '%s\n' "$@" | sort | uniq -d)
  [ -z "$dup" ] || { echo "run name given twice: $dup"; return 1; }
  for n in "$@"; do
    [ ! -e "$R/$n" ] || { echo "run folder exists, not overwriting: $R/$n"; return 1; }
  done
}

# 판을 차례로 돈다. 끝 코드는 파일 머리의 끝 코드와 같다
run_all() {
  local n attempt used check rc orc status=0 gstall sf stop
  for n in "$@"; do
    # 같은 장면의 g 칸 멈춤 판은 파일에 남겨 사슬을 다시 띄워도 이어서 센다
    sf=$R/gstall_${n%%_*}.txt stop=$R/stop_${n%%_*}.txt
    gstall=$(sort -u "$sf" 2>/dev/null | grep -c .)
    # 이미 조기 종료한 장면(접촉, 멈춤 두 판)은 다시 띄워도 더 돌지 않는다
    if [ -s "$stop" ] || [ "$gstall" -ge 2 ]; then
      echo "$n: EARLY STOP (earlier): $(cat "$stop" 2>/dev/null || echo "g stalls $gstall"), not run" \
        | tee -a "$R/rtf_runs.txt"
      return 4
    fi
    used=$(ls -d "$R/$n".discard_* 2>/dev/null | wc -l)
    if [ "$used" -ge 3 ]; then
      echo "$n: no run (three discards)" | tee -a "$R/rtf_runs.txt"; status=3; continue
    fi
    for attempt in $(seq $((used + 1)) 3); do
      one "$n"; orc=$?
      [ $orc = 0 ] || { echo "$n: run setup failed (rc=$orc), stopping" | tee -a "$R/rtf_runs.txt"; return 1; }
      check=$(metrics --check "$R/$n" 2>"$R/$n/check.err"); rc=$?
      echo "$n attempt $attempt rc=$rc $check" | tee -a "$R/rtf_runs.txt"
      case $rc in
        0) break ;;
        3) mv "$R/$n" "$R/$n.discard_$(date +%m%d_%H%M%S)_$attempt"
           if [ "$attempt" = 3 ]; then echo "$n: no run (three discards)" | tee -a "$R/rtf_runs.txt"; status=3; fi ;;
        4) echo "$n: EARLY STOP: contact in a g run, the rest of this scene is not run" | tee -a "$R/rtf_runs.txt"
           echo "contact in $n" >> "$stop"
           return 4 ;;
        5) echo "$n: SETUP ERROR: G did not run in a g run, or G is in an rpp run (criteria 3), stopping" \
             | tee -a "$R/rtf_runs.txt"
           return 1 ;;
        6) grep -qx "$n" "$sf" 2>/dev/null || echo "$n" >> "$sf"
           gstall=$(sort -u "$sf" | grep -c .)
           if [ "$gstall" -ge 2 ]; then
             echo "$n: EARLY STOP: second g run with a 10 s stall in this scene, the rest of this scene is not run" \
               | tee -a "$R/rtf_runs.txt"
             echo "second g stall in $n" >> "$stop"
             return 4
           fi
           break ;;
        *) echo "$n: g_metrics --check failed (rc=$rc), stopping; see $R/$n/check.err" | tee -a "$R/rtf_runs.txt"
           return 1 ;;
      esac
    done
  done
  return $status
}

# 이 장면의 버리지 않은 판 폴더를 모두 읽어 요약과 판정을 쓴다
summarize() {
  local scene=$1 runs=() d
  for d in "$R/${scene}_"*; do
    case $d in *.discard_*|*.precheck_fail_*) continue ;; esac
    [ -d "$d/bag" ] && runs+=("$d")
  done
  [ ${#runs[@]} -gt 0 ] || { echo "nothing to summarize"; return 0; }
  local base=$R/summary_${scene}
  metrics "${runs[@]}" --json "$base.jsonl" --summary "$base.md" --csv "$base.csv" > "$base.txt" 2> "$base.err"
  local rc=$?
  cat "$base.md"
  echo "summarized ${#runs[@]} runs rc=$rc -> $base.md" | tee -a "$R/rtf_runs.txt"
  [ $rc = 0 ] || return 1
  "$PY" "$HERE/judge.py" --scene "$scene" "$base.jsonl" --md "$R/judge_${scene}.md"
  echo "judge rc=$? -> $R/judge_${scene}.md" | tee -a "$R/rtf_runs.txt"
  return 0
}

# 떠 있는 Gazebo: 명령줄이 "gz sim"으로 시작하는 프로세스만(다른 세션 감시 줄의 글자는 세지 않음)
GZ_PROC='^gz sim( |$)'
gz_running() { pgrep -f "$GZ_PROC" > /dev/null; }

# 시험은 RUN_G_LIB=1로 source해 위 함수만 쓴다(Gazebo · ROS 없이)
[ -z "${RUN_G_LIB:-}" ] || return 0
[ $# -ge 2 ] || { echo "usage: run_g.sh <scene> <run>...   e.g. run_g.sh fleet8 g1 rpp1 rpp2 g2"; exit 2; }
SCENE=$1; shift
mapfile -t names < <(expand_names "$SCENE" "$@") || exit 2
[ ${#names[@]} = $# ] || exit 2
names_free "${names[@]}" || exit 2
[ -f "$PARAMS_SRC" ] || { echo "no params file $PARAMS_SRC"; exit 2; }
[ -x "$PRECHECK" ] || { echo "no precheck $PRECHECK"; exit 2; }

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
source "$B/install/local_setup.bash" || { echo "no build at $B"; exit 1; }
unset RMW_IMPLEMENTATION FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
source "$SIMENV" "$DOMAIN" || { echo "simenv refused domain $DOMAIN"; exit 1; }

# 잠금: 무거운 실행 잠금과 Gazebo 잠금을 사슬 내내 쥔다
exec 8>>"$HEAVY_LOCK" 9>>"$GZ_LOCK" || exit 1
flock -n 8 || { echo "waiting for $HEAVY_LOCK $(date +%T)"; flock 8; }
flock -n 9 || { echo "waiting for $GZ_LOCK $(date +%T)"; flock 9; }
names_free "${names[@]}" || exit 2
if gz_running; then
  echo "gz sim already running; abort"; pgrep -af "$GZ_PROC"; exit 1
fi
mkdir -p "$R" || exit 1
export GZ_CHAIN=mppig_$$ GZ_GUARD_DIR=$R/guard_$$
mkdir -p "$GZ_GUARD_DIR" || exit 1
CODE=${CODE_SHA:-$(git -C "$W" rev-parse HEAD 2>/dev/null || echo unknown)}
{ echo "code $CODE"; echo "build $B"; echo "domain $DOMAIN"; echo "params $PARAMS_SRC"; echo "runs ${names[*]}"
  date -Is; } > "$R/code_${SCENE}_$(date +%H%M%S).txt"

run_all "${names[@]}"; ran=$?
summarize "$SCENE"; summed=$?
gz_clear all > /dev/null 2>&1
echo "all done ran=$ran $(date -Is)"
[ $ran = 1 ] && exit 1
[ $ran = 4 ] && exit 4
[ $summed != 0 ] && exit 1
exit $ran
