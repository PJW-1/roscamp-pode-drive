#!/usr/bin/env bash
# TT-75 v2 Gazebo 판(기준 docs/cleaner_static_v2_gz_criteria_2026-12-05.md 1 · 3 · 4절), 이 PC(WSL)용, headless.
# 12-04 results/2026-12-04/cleaner_static/scripts/run_boards.sh를 v2용으로 고쳤다.
# 사용: run_boards.sh <판 이름...>   판 이름은 <묶음>_<번호>(scenes.py: v5_1 ... v7_3, v6_1 ... v6_3).
#       run_boards.sh all          필수 판 모두(기준 4절 순서: V5 -> V8b -> V1 -> V2 -> V3 -> V7)
#       run_boards.sh spare        여유 판 V6 세 판(all에 들지 않는다)
# 판마다 board_mover.py가 물체를 놓고 치우며, CLEAN_LAPS_END(운반 판은 출고 8건도) 3 s 뒤나 시뮬 900 s에 끝낸다.
# 판이 끝나면 analyze.py --check로 버릴 판(실시간 비 < 0.9, 물체 자세 기록 없음 · 0.01 m 넘게 다름, V8b 끼임 없음)을
# 가려 <판>.discard_<시각>으로 옮기고 같은 이름으로 다시 돈다(까닭을 합쳐 두 번까지, 기준 1.2절).
# 이미 있는 판 폴더는 덮어쓰지 않는다. --check가 0 · 3 말고 다른 끝 코드(분석 오류)면 그 자리에서 멈춘다.
# 앞 단계 멈춤(기준 4절): V5 · V8b 판은 끝나자마자 analyze.py로 판정한다. 그 묶음에 불합격 · 판정 못 함 ·
# 판 없음이 하나라도 있으면 그 묶음을 마친 뒤 다음 묶음의 판을 띄우지 않는다(판정이 끝나기 전에 다음 판을 띄우지 않음).
# 로봇 쪽 끼임 판정(match)은 nav_overrides로 넣고, 판마다 pode3 controller_server의 실제 값
# (FollowWall.static_watch.progress_mode, .detect)을 읽어 run_meta.txt에 적는다. 다르거나 4분 안에 못 읽으면 멈춘다.
# 끝에서(멈췄을 때도) 돈 판을 모두 판정해 analysis.jsonl · judge.txt에 남긴다.
# 끝 코드: 0 모두 합격, 1 분석 오류 · 설정 오류, 4 불합격 · 판정 못 함 · 버림이 있음, 3 세 번 버린 이름이 있음,
#          5 앞 단계(V5 · V8b) 멈춤.
# 빌드는 먼저(README 1절): ~/gg_build/w5_tt75gz
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)  # 저장소 뿌리(이 파일은 results/2026-12-05/cleaner_static_v2_gz/scripts/)
B=${BUILD_DIR:-$HOME/gg_build/w5_tt75gz}
R=${RUNS_DIR:-$HOME/gz_runs/cleaner_v2_gz}
DOMAIN=85
lpid=""; bpid=""; mpid=""
stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
on_signal() {
  for g in $mpid $bpid $lpid; do stop_group "$g"; done
  exit 130
}
trap on_signal INT TERM

PY=${PY:-python3}  # 시험이 Windows에서 다른 파이썬을 넘긴다
HERE_PY=$(cygpath -m "$HERE" 2>/dev/null || echo "$HERE")  # Windows Git bash 시험: 파이썬이 읽는 경로
scenes_py() { "$PY" -c "import sys; sys.path.insert(0, '$HERE_PY'); import scenes; $1"; }

# pode3 FollowWall static_watch의 실제 값. 0 맞음, 1 다름, 2 아직 못 읽음. $1 = cleaner_static_watch 값
check_nav() {
  local pm det want
  pm=$(timeout 15 ros2 param get /pode3/controller_server FollowWall.static_watch.progress_mode 2>/dev/null) \
    || return 2
  det=$(timeout 15 ros2 param get /pode3/controller_server FollowWall.static_watch.detect 2>/dev/null) || return 2
  want=False; [ "$1" = true ] && want=True
  echo "nav params: progress_mode '$pm', detect '$det' (want $PROGRESS_MODE, $want)" >> "$out/run_meta.txt"
  [[ $pm == *": $PROGRESS_MODE" && $det == *": $want" ]] || return 1
}

# 관제 파라미터 사본 $1: 저장소 fleet_params.yaml에서 관제 값(scenes.MANAGER)과 clean_edge_every=$2의
# 줄 값만 바꾸고(뒤 주석은 그대로) 바뀌었는지 본다. 12-04와 같이 launch 인자 fleet_params_file로 넘긴다
write_params() {
  local P=$1 key val set=0
  cp "$W/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$P" || return 1
  while read -r key val; do
    sed -i -E "s/^$key: [^ #]+( +#|$)/$key: $val\1/" "$P"
    grep -qE "^$key: $val( |$)" "$P" || { echo "params: $key not set to $val"; return 1; }
    set=$((set + 1))
  done < <(scenes_py "m = dict(scenes.MANAGER, clean_edge_every=$2)
print('\n'.join(f'{k} {v}' for k, v in m.items()))" | tr -d '\r')
  [ "$set" = 5 ] || { echo "params: set $set of 5 values"; return 1; }
}

one() {  # $1 = 판 이름. 판 폴더를 만들고 launch, bag, mover를 돌린다. 설정이 틀리면 1
  local n=$1 out=$R/$1
  read -r scene edge watch fleet < <(scenes_py "b = scenes.board_of('$n')
print(b.scene, b.edge_every, b.watch, 'true' if b.fleet else 'false')")
  mkdir -p "$out" && cd "$out" || return 1
  local P=$out/fleet_params.yaml
  write_params "$P" "$edge" || { echo "[$n] params copy failed"; return 1; }
  local scen=$HERE/v7_cleaner_alone.yaml
  [ "$fleet" = true ] && scen=gz_v7
  t0=$(date +%s)
  echo "[$n] start $(date -Is) code=$CODE scene=$scene edge_every=$edge static_watch=$watch fleet=$fleet" \
       "domain=$DOMAIN build=$B nav_overrides=$MATCH" | tee "$out/run_meta.txt"
  grep -E "^clean_(static_obstacle|obstacle_skip_rest|obstacle_wait_s|max_laps|edge_every):" "$P" \
    >> "$out/run_meta.txt"
  setsid timeout -s INT -k 60 20m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:="$scen" \
      monitor:=false sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      fleet_params_file:="$P" cleaner_follow_wall:=true cleaner_static_watch:="$watch" \
      nav_overrides:="$MATCH" result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state /pode3/FollowWall/state \
      /pode3/FollowWall/static_watch /pode3/cmd_vel /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth \
      /pode3/odom /pode3/amcl_pose /pode3/scan /pode3/plan /pode3/tf /pode3/tf_static /tf /tf_static \
      > "$out/bag.log" 2>&1 &
  bpid=$!
  setsid python3 "$HERE/board_mover.py" --run "$n" --out "$out" > "$out/board_mover.log" 2>&1 &
  mpid=$!
  # 메모리: 10 s마다 MemAvailable(MB), gz sim RSS 합(MB), load. 1500 MB 밑이면 판을 멈춘다
  # 끼임 판정 값: 20 s 뒤부터 읽고, 다르거나 240 s 안에 못 읽으면 판을 멈춘다(PARAMSTOP)
  echo "# t_s mem_available_mb gz_rss_mb load1" > "$out/mem.txt"
  local navok="" el
  while kill -0 $lpid 2>/dev/null && kill -0 $mpid 2>/dev/null; do
    el=$(( $(date +%s) - t0 ))
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
    echo "$el $avail $rss $(cut -d' ' -f1 /proc/loadavg)" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$n] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"; touch "$out/MEMSTOP"; break
    fi
    if [ -z "$navok" ] && [ "$el" -ge 20 ]; then
      check_nav "$watch"; case $? in
        0) navok=1 ;;
        1) echo "[$n] PARAMSTOP FollowWall static_watch differs" | tee -a "$out/run_meta.txt"
           touch "$out/PARAMSTOP"; break ;;
        *) if [ "$el" -ge 240 ]; then
             echo "[$n] PARAMSTOP FollowWall static_watch unreadable after ${el}s" | tee -a "$out/run_meta.txt"
             touch "$out/PARAMSTOP"; break
           fi ;;
      esac
    fi
    sleep 10
  done
  # CPU: pode3 프로세스의 누적 CPU 초(times)와 산 시간(etimes)
  ps -eo pid,times,etimes,args | grep -E "pode3|controller_server|pode_fsm" | grep -v grep > "$out/cpu.txt"
  echo "[$n] end after $(( $(date +%s) - t0 ))s $(date -Is) mover=$(tail -1 "$out/board_mover.jsonl" 2>/dev/null)" \
    | tee -a "$out/run_meta.txt"
  stop_group $mpid; stop_group $bpid; stop_group $lpid
  mpid=""; bpid=""; lpid=""
  sleep 3
  ps -eo pid,pgid,args | grep -E "gz sim|ros2 launch|ros2 bag|controller_server|component_container|parameter_bridge" \
    | grep -v grep >> "$out/leftover_ps.txt"
  cd "$HOME"
}

analyze() { "$PY" "$HERE/analyze.py" "$@"; }

is_gate() { case " $GATES " in *" $1 "*) return 0 ;; esac; return 1; }

# 판마다 돌리고 analyze.py --check로 버릴지 본다. 0이면 다음 판, 3이면 버리고 다시(두 번까지),
# 그 밖의 끝 코드(분석 오류)나 설정 오류면 그 자리에서 멈춘다(끝 코드 1).
# V5 · V8b 판은 남기자마자 판정해, 그 묶음에 불합격 · 판정 못 함 · 판 없음이 있으면 다음 묶음 앞에서 멈춘다(5)
run_all() {
  local n g attempt check rc status=0 gate_bad=""
  for n in "$@"; do
    g=${n%_*}
    if [ -n "$gate_bad" ] && [ "$g" != "$gate_bad" ]; then
      echo "stage stop: $gate_bad has a run that did not pass; not starting $n" | tee -a "$R/rtf_runs.txt"
      return 5
    fi
    for attempt in 1 2 3; do
      one "$n" || { echo "$n: run setup failed, stopping" | tee -a "$R/rtf_runs.txt"; return 1; }
      if [ -e "$R/$n/PARAMSTOP" ]; then
        echo "$n: nav params wrong or unreadable, stopping; see $R/$n/run_meta.txt" | tee -a "$R/rtf_runs.txt"
        return 1
      fi
      check=$(analyze --check "$R/$n" 2>"$R/$n/check.err"); rc=$?
      echo "$n attempt $attempt rc=$rc $check" | tee -a "$R/rtf_runs.txt"
      case $rc in
        0) break ;;
        3) mv "$R/$n" "$R/$n.discard_$(date +%H%M%S)_$attempt"
           if [ $attempt = 3 ]; then echo "$n: no run (three discards)" | tee -a "$R/rtf_runs.txt"; status=3; fi ;;
        *) echo "$n: analyze --check failed (rc=$rc), stopping; see $R/$n/check.err" | tee -a "$R/rtf_runs.txt"
           return 1 ;;
      esac
    done
    if is_gate "$g"; then
      if [ ! -d "$R/$n" ]; then
        gate_bad=$g  # 판 없음 = 판정 못 함
        continue
      fi
      analyze "$R/$n" > "$R/$n/gate.txt" 2> "$R/$n/gate.err"; rc=$?
      echo "$n gate rc=$rc $(cat "$R/$n/gate.txt")" | tee -a "$R/rtf_runs.txt"
      case $rc in
        0) ;;
        4) gate_bad=$g ;;
        *) echo "$n: analyze failed (rc=$rc), stopping; see $R/$n/gate.err" | tee -a "$R/rtf_runs.txt"
           return 1 ;;
      esac
    fi
  done
  return $status
}

# 남은 판 폴더를 모두 판정해 analysis.jsonl · judge.txt에 남긴다(끝 코드는 analyze.py의 것: 4면 불합격 · 판정 못 함 · 버림)
judge_all() {
  local n runs=()
  for n in "$@"; do [ -d "$R/$n" ] && runs+=("$R/$n"); done
  [ ${#runs[@]} -gt 0 ] || { echo "nothing to judge"; return 0; }
  analyze "${runs[@]}" --json "$R/analysis.jsonl" > "$R/judge.txt" 2> "$R/judge.err"
  local rc=$?
  cat "$R/judge.txt"
  echo "judged ${#runs[@]} runs rc=$rc -> $R/analysis.jsonl" | tee -a "$R/rtf_runs.txt"
  return $rc
}

# 판을 돌리고 끝에서 판정한다. 분석 · 설정 오류(1), 앞 단계 멈춤(5), 판정 끝 코드, 세 번 버림(3) 순으로 앞선다
boards() {
  run_all "$@"; local ran=$?
  judge_all "$@"; local judged=$?
  echo "all done $(date -Is)"
  if [ $ran = 1 ] || [ $ran = 5 ]; then return $ran; fi
  if [ $judged != 0 ]; then return $judged; fi
  return $ran
}

GATES=$(scenes_py "print(' '.join(scenes.GATES))" 2>/dev/null || echo "v5 v8b")
PROGRESS_MODE=$(scenes_py "print(scenes.PROGRESS_MODE)" 2>/dev/null || echo match)
MATCH=$W/$(scenes_py "print(scenes.NAV_OVERRIDES)" 2>/dev/null)

# 시험은 RUN_BOARDS_LIB=1로 source해 위 함수만 쓴다(Gazebo · ROS 없이)
[ -z "${RUN_BOARDS_LIB:-}" ] || return 0
cd "$HOME" || exit 1
[ $# -gt 0 ] || { echo "usage: run_boards.sh <run...>|all|spare"; exit 2; }

if [ "$1" = all ]; then
  set -- $(scenes_py "print(' '.join(scenes.runs_of(scenes.ORDER)))")
elif [ "$1" = spare ]; then
  set -- $(scenes_py "print(' '.join(scenes.runs_of(scenes.SPARE)))")
fi
for n in "$@"; do
  scenes_py "scenes.board_of('$n')" 2>/dev/null || { echo "bad run name: $n"; exit 2; }
  [ ! -e "$R/$n" ] || { echo "run folder exists, not overwriting: $R/$n"; exit 2; }
done
# 로봇 쪽 끼임 판정 파일(로봇 쪽 트랙이 만든다). 없으면 판을 시작하지 않는다
[ -f "$MATCH" ] || { echo "no nav_overrides file $MATCH (merge the robot-side branch first)"; exit 2; }

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_deps_ws/install/setup.bash" 2>/dev/null
source "$HOME/pinky_deps_ws/install/local_setup.bash" 2>/dev/null
source "$B/install/local_setup.bash" || { echo "no build at $B"; exit 1; }
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# launch는 자기 자식에게만 GZ_PARTITION · GZ_IP를 준다. board_mover.py가 같은 Gazebo를 찾도록 같은 값을 내보낸다
export GZ_PARTITION=fleet_gz_$DOMAIN GZ_IP=127.0.0.1
# WSL에서는 GPU로 lidar를 그린다(빠지면 실시간 비가 0.4로 떨어진 일이 있다, 12-03 c2c4 첫 배치). run_bench.sh와 같게
grep -qi microsoft /proc/version 2>/dev/null && export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
# 무거운 실행 잠금(12-04 run_boards.sh · run_bench.sh와 같은 mkdir 잠금 폴더). 다른 Gazebo 작업과 겹치지 않게
# 판 묶음 내내 쥔다. RUN_BOARDS_LOCK= 로 끈다
LOCKD=${RUN_BOARDS_LOCK-/mnt/c/Users/pjw/ros2camp/.heavy_run.lock}
if [ -n "$LOCKD" ]; then
  until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
  echo "run_boards(cleaner_v2_gz) $$ $(date -Is)" > "$LOCKD/owner"
  trap 'rm -rf "$LOCKD"' EXIT
fi
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS

if pgrep -f "gz sim" > /dev/null; then
  echo "gz sim already running; abort"; exit 1
fi
mkdir -p "$R"
# WSL git은 Windows 작업 폴더를 못 읽는다(12-04 "code unknown"): 주 세션이 CODE_SHA로 넘긴다
CODE=${CODE_SHA:-$(git -C "$W" rev-parse HEAD 2>/dev/null || echo unknown)}
{ echo "code $CODE"; echo "build $B"; echo "domain $DOMAIN"; date -Is; } > "$R/code_$(date +%H%M%S).txt"

boards "$@"
exit $?
