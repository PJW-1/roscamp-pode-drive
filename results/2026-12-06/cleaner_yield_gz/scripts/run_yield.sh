#!/usr/bin/env bash
# 청소 로봇 비키기 Gazebo 판(G9b-a, 2026-12-06), 이 PC(WSL)용, headless. README.md 5절.
# 12-05 results/2026-12-05/cleaner_static_v2_gz_rerun/scripts/run_boards.sh에서 물체 · 앞 단계 · 끼임 판정을 빼고
# 장면(scenes.SCENES) × 칸(scenes.CELLS + EXTRA_PARAMS)을 N판 돌리게 고쳤다.
# 사용: run_yield.sh <장면> <칸> <N> [첫 번호]     예: run_yield.sh fleet8 baseline 5
#   판 이름 <장면>_<칸>_<번호>, 판 폴더 $RUNS_DIR/<판 이름>. 이미 있는 판 폴더는 덮어쓰지 않는다(멈춤).
#   판마다 end_watch.py가 CLEAN_LAPS_END(fleet8은 출고 8건도) 3 s 뒤나 시뮬 900 s에 끝낸다(launch 상한 20분).
#   판이 끝나면 yield_metrics.py --check로 버릴 판(실시간 비 < 0.9, end_watch 끝 기록이 laps_end · limit이 아님,
#   MEMSTOP)을 <판>.discard_<월일>_<시각>_<시도>로 옮기고
#   같은 이름으로 다시 돈다(이름마다 세 번까지, 남은 버린 판도 센다).
#   끝에서 이 장면 · 칸의 버리지 않은 판 폴더를 모두 읽어 summary_<장면>_<칸>.md · .csv · .jsonl을 쓴다.
# 환경 변수
#   BUILD_DIR    빌드(install)가 있는 colcon 폴더(기본 ~/gg_build/w6-yieldgz). 시험할 관제 코드의 빌드다
#   PARAMS_SRC   관제 파라미터 원본(기본 이 저장소의 fleet_params.yaml). 칸 값만 바꾼 사본을 판 폴더에 둔다.
#                새 파라미터(EXTRA_PARAMS)는 이 파일과 빌드에 그 키가 있어야 한다(없으면 멈춤)
#   EXTRA_PARAMS "키=값 키=값": 칸 값 위에 더 바꿀 관제 값(G9b-b 새 플래그용). 판 폴더 run_meta.txt에 남는다
#   RUNS_DIR     판 폴더 뿌리(기본 ~/gz_runs/cleaner_yield_gz)
#   DOMAIN       ROS_DOMAIN_ID(기본 64). 다른 Gazebo와 겹치지 않게
#   CODE_SHA     run_meta에 적을 코드 SHA(WSL git이 Windows 작업 폴더를 못 읽을 때)
#   RUN_YIELD_LOCK 무거운 실행 잠금 폴더(기본 /mnt/c/Users/pjw/ros2camp/.heavy_run.lock, 빈 값이면 끔)
# 끝 코드: 0 모두 돎, 1 설정 · 분석 오류, 2 사용법, 3 세 번 버린 이름이 있음.
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)  # 저장소 뿌리(이 파일은 results/2026-12-06/cleaner_yield_gz/scripts/)
B=${BUILD_DIR:-$HOME/gg_build/w6-yieldgz}
R=${RUNS_DIR:-$HOME/gz_runs/cleaner_yield_gz}
DOMAIN=${DOMAIN:-64}
PARAMS_SRC=${PARAMS_SRC:-$W/pc/fleet_core/fleet_core/data/fleet_params.yaml}
lpid=""; bpid=""; wpid=""
# 12-07 메모리 안전장치: 차례 사슬이 GZ_GUARD(gz_guard.sh 경로)를 주면 판마다 앞 · 뒤에서 부른다(없으면 아무것도 안 함)
if [ -n "${GZ_GUARD:-}" ]; then . "$GZ_GUARD" || exit 1; fi
gz_hook_pre() { if type gz_guard_pre >/dev/null 2>&1; then gz_guard_pre; else return 0; fi; }
gz_hook_post() { if type gz_guard_post >/dev/null 2>&1; then gz_guard_post; else return 0; fi; }
stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
on_signal() {
  for g in $wpid $bpid $lpid; do stop_group "$g"; done
  exit 130
}
trap on_signal INT TERM

PY=${PY:-python3}  # 시험이 Windows에서 다른 파이썬을 넘긴다
HERE_PY=$(cygpath -m "$HERE" 2>/dev/null || echo "$HERE")
scenes_py() { "$PY" -c "import sys; sys.path.insert(0, '$HERE_PY'); import scenes; $1"; }

# 관제 파라미터 사본 $1: PARAMS_SRC에서 칸 $2(+ EXTRA_PARAMS $3)의 줄 값만 바꾸고(뒤 주석은 그대로) 바뀌었는지 본다.
# 원본에 없는 키는 더하지 않고 멈춘다(관제가 모르는 키는 거절한다: params.py load_params)
write_params() {
  local P=$1 key val set=0 want
  cp "$PARAMS_SRC" "$P" || return 1
  want=$(scenes_py "print('\n'.join(f'{k} {v}' for k, v in scenes.cell_params('$2', '''$3''').items()))" \
         | tr -d '\r') || { echo "params: bad cell $2 or EXTRA_PARAMS '$3'"; return 1; }
  while read -r key val; do
    [ -n "$key" ] || continue
    grep -qE "^$key:" "$P" || { echo "params: $key not in $PARAMS_SRC (merge the branch that adds it)"; return 1; }
    sed -i -E "s/^$key: [^ #]+( +#|$)/$key: $val\1/" "$P"
    grep -qE "^$key: $val( |$)" "$P" || { echo "params: $key not set to $val"; return 1; }
    set=$((set + 1))
  done <<< "$want"
  [ "$set" -gt 0 ] || { echo "params: nothing set"; return 1; }
}

# launch, bag, end_watch를 띄워 lpid · bpid · wpid에 둔다. $1 판 이름 $2 판 폴더 $3 관제 파라미터 $4 시나리오
start_run() {
  local n=$1 out=$2 P=$3 scen=$4
  # shellcheck disable=SC2086
  setsid timeout -s INT -k 60 20m ros2 launch fleet_gz_sim gz.launch.py $LAUNCH_ARGS scenario:="$scen" \
      fleet_params_file:="$P" nav_overrides:="$NAV" result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state /pode1/sim/truth /pode2/sim/truth \
      /pode3/sim/truth /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel /pode3/odom \
      > "$out/bag.log" 2>&1 &
  bpid=$!
  setsid python3 "$HERE/end_watch.py" --run "$n" --out "$out" > "$out/end_watch.log" 2>&1 &
  wpid=$!
}

one() {  # $1 = 판 이름. 판 폴더를 만들고 launch, bag, end_watch를 돌린다. 설정이 틀리면 1
  gz_hook_pre || { echo "[$1] memory guard: no run (see GZ_GUARD_DIR/guard.log)"; return 1; }
  local n=$1 out=$R/$1 scene cell scen local_file t0 el avail rss navlog=""
  read -r scene cell scen local_file < <(scenes_py "s, c, _ = scenes.parse_run('$n'); x = scenes.SCENES[s]
print(s, c, x.scenario, 'true' if x.local_file else 'false')" | tr -d '\r')
  [ "$local_file" = true ] && scen=$HERE/$scen
  mkdir -p "$out" && cd "$out" || return 1
  local P=$out/fleet_params.yaml
  write_params "$P" "$cell" "$EXTRA_PARAMS" || { echo "[$n] params copy failed"; return 1; }
  t0=$(date +%s)
  echo "[$n] start $(date -Is) code=$CODE scene=$scene cell=$cell scenario=$scen domain=$DOMAIN build=$B" \
       "params_src=$PARAMS_SRC extra='$EXTRA_PARAMS' nav_overrides=$NAV" | tee "$out/run_meta.txt"
  echo "launch: $LAUNCH_ARGS" >> "$out/run_meta.txt"
  grep -E "^clean_(hold_check|base_check|conflict_ahead_m|static_obstacle|obstacle_skip_rest|obstacle_wait_s|max_laps|edge_every):" \
    "$P" >> "$out/run_meta.txt"
  for kv in $EXTRA_PARAMS; do grep -E "^${kv%%=*}:" "$P" >> "$out/run_meta.txt"; done
  start_run "$n" "$out" "$P" "$scen"
  # 메모리: 10 s마다 MemAvailable(MB), gz sim RSS 합(MB), load. 1500 MB 밑이면 판을 멈춘다(MEMSTOP)
  echo "# t_s mem_available_mb gz_rss_mb load1" > "$out/mem.txt"
  while kill -0 $lpid 2>/dev/null && kill -0 $wpid 2>/dev/null; do
    el=$(( $(date +%s) - t0 ))
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
    echo "$el $avail $rss $(cut -d' ' -f1 /proc/loadavg)" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$n] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"; touch "$out/MEMSTOP"; break
    fi
    # 청소 로봇 Nav2의 끼임 판정 값은 적기만 한다(12-05 V6과 같은 설정인지 사람이 본다)
    if [ -z "$navlog" ] && [ "$el" -ge 60 ]; then
      navlog=1
      echo "nav params: $(timeout 15 ros2 param get /pode3/controller_server FollowWall.static_watch.progress_mode 2>&1 | tr '\n' ' ')" \
           >> "$out/run_meta.txt"
    fi
    sleep 10
  done
  echo "[$n] end after $(( $(date +%s) - t0 ))s $(date -Is) watch=$(tail -1 "$out/end_watch.jsonl" 2>/dev/null)" \
    | tee -a "$out/run_meta.txt"
  stop_group $wpid; stop_group $bpid; stop_group $lpid
  wpid=""; bpid=""; lpid=""
  sleep 3
  ps -eo pid,pgid,args | grep -E "gz sim|ros2 launch|ros2 bag|controller_server|component_container|parameter_bridge" \
    | grep -v grep >> "$out/leftover_ps.txt"
  gz_hook_post || echo "[$1] memory guard: cleanup after the run failed (STOP set)"
  cd "$HOME"
}

metrics() { "$PY" "$HERE/yield_metrics.py" "$@"; }

# 판 이름들의 폴더가 아직 없는가. 잠금 전에 한 번, 잠금을 쥔 뒤 다시 본다(같은 이름을 기다리던 다른 호출이 먼저 돌았을 수 있다)
names_free() {
  local n
  for n in "$@"; do
    [ ! -e "$R/$n" ] || { echo "run folder exists, not overwriting: $R/$n"; return 1; }
  done
}

# 판을 돌리고 --check로 버릴지 본다. 0이면 다음 판, 3이면 버리고 다시, 그 밖(분석 오류)이나 설정 오류면 멈춘다(1)
run_all() {
  local n attempt used check rc status=0
  for n in "$@"; do
    used=$(ls -d "$R/$n".discard_* 2>/dev/null | wc -l)
    if [ "$used" -ge 3 ]; then
      echo "$n: no run (three discards)" | tee -a "$R/rtf_runs.txt"; status=3; continue
    fi
    for attempt in $(seq $((used + 1)) 3); do
      one "$n" || { echo "$n: run setup failed, stopping" | tee -a "$R/rtf_runs.txt"; return 1; }
      check=$(metrics --check "$R/$n" 2>"$R/$n/check.err"); rc=$?
      echo "$n attempt $attempt rc=$rc $check" | tee -a "$R/rtf_runs.txt"
      case $rc in
        0) break ;;
        3) mv "$R/$n" "$R/$n.discard_$(date +%m%d_%H%M%S)_$attempt"
           if [ "$attempt" = 3 ]; then echo "$n: no run (three discards)" | tee -a "$R/rtf_runs.txt"; status=3; fi ;;
        *) echo "$n: yield_metrics --check failed (rc=$rc), stopping; see $R/$n/check.err" | tee -a "$R/rtf_runs.txt"
           return 1 ;;
      esac
    done
  done
  return $status
}

# 이 장면 · 칸의 버리지 않은 판 폴더를 모두 읽어 요약을 쓴다
summarize() {
  local scene=$1 cell=$2 runs=() d
  for d in "$R/${scene}_${cell}_"*; do
    case $d in *.discard_*) continue ;; esac
    [ -d "$d/bag" ] && runs+=("$d")
  done
  [ ${#runs[@]} -gt 0 ] || { echo "nothing to summarize"; return 0; }
  local base=$R/summary_${scene}_${cell}
  metrics "${runs[@]}" --json "$base.jsonl" --summary "$base.md" --csv "$base.csv" > "$base.txt" 2> "$base.err"
  local rc=$?
  cat "$base.md"
  echo "summarized ${#runs[@]} runs rc=$rc -> $base.md" | tee -a "$R/rtf_runs.txt"
  return $rc
}

LAUNCH_ARGS=$(scenes_py "print(' '.join(scenes.LAUNCH_ARGS))" 2>/dev/null | tr -d '\r')
NAV=$W/$(scenes_py "print(scenes.NAV_OVERRIDES)" 2>/dev/null | tr -d '\r')

# 시험은 RUN_YIELD_LIB=1로 source해 위 함수만 쓴다(Gazebo · ROS 없이)
[ -z "${RUN_YIELD_LIB:-}" ] || return 0
[ $# -ge 3 ] || { echo "usage: run_yield.sh <scene> <cell> <N> [first index]"; exit 2; }
SCENE=$1; CELL=$2; N=$3; FIRST=${4:-1}
case "$N$FIRST" in *[!0-9]*) echo "N and first index must be numbers"; exit 2 ;; esac
names=()
for i in $(seq "$FIRST" $((FIRST + N - 1))); do
  n=${SCENE}_${CELL}_$i
  scenes_py "scenes.parse_run('$n'); scenes.cell_params('$CELL', '''$EXTRA_PARAMS''')" 2>/dev/null \
    || { echo "bad run name or cell: $n (EXTRA_PARAMS='$EXTRA_PARAMS')"; exit 2; }
  names+=("$n")
done
names_free "${names[@]}" || exit 2
[ -f "$NAV" ] || { echo "no nav_overrides file $NAV"; exit 2; }
[ -f "$PARAMS_SRC" ] || { echo "no params file $PARAMS_SRC"; exit 2; }

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_deps_ws/install/setup.bash" 2>/dev/null
source "$HOME/pinky_deps_ws/install/local_setup.bash" 2>/dev/null
source "$B/install/local_setup.bash" || { echo "no build at $B"; exit 1; }
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=fleet_gz_$DOMAIN GZ_IP=127.0.0.1
# WSL에서는 GPU로 lidar를 그린다(빠지면 실시간 비가 0.4로 떨어진 일이 있다). run_boards.sh와 같게
grep -qi microsoft /proc/version 2>/dev/null && export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
LOCKD=${RUN_YIELD_LOCK-/mnt/c/Users/pjw/ros2camp/.heavy_run.lock}
if [ -n "$LOCKD" ]; then
  until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
  echo "run_yield($SCENE $CELL) $$ $(date -Is)" > "$LOCKD/owner"
  trap 'rm -rf "$LOCKD"' EXIT
  names_free "${names[@]}" || exit 2
fi
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS

if pgrep -f "gz sim" > /dev/null; then
  echo "gz sim already running; abort"; exit 1
fi
mkdir -p "$R"
CODE=${CODE_SHA:-$(git -C "$W" rev-parse HEAD 2>/dev/null || echo unknown)}
{ echo "code $CODE"; echo "build $B"; echo "domain $DOMAIN"; echo "params $PARAMS_SRC"; echo "extra $EXTRA_PARAMS"
  date -Is; } > "$R/code_${SCENE}_${CELL}_$(date +%H%M%S).txt"

run_all "${names[@]}"; ran=$?
summarize "$SCENE" "$CELL"; summed=$?
echo "all done $(date -Is)"
[ $ran = 1 ] && exit 1
[ $summed != 0 ] && exit 1
exit $ran
