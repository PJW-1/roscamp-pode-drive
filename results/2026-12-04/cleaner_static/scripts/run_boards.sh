#!/usr/bin/env bash
# TT-75 Gazebo 판(기준 docs/cleaner_static_obstacle_criteria_2026-12-03.md 3.1절), 이 PC(WSL)용, headless.
# 사용: run_boards.sh <판 이름...>   판 이름은 <묶음>_<번호>(scenes.py: g1_1 ... g8b_2, ref_off_1).
#       run_boards.sh all          모든 판(기준 4절 순서: G5 -> G1~G4 -> G7 -> G8a -> G8b -> G6, 끝에 ref_off)
# 판마다 board_mover.py가 물체를 놓고 치우며, CLEAN_LAPS_END(운반 판은 출고 8건도) 3 s 뒤나 시뮬 900 s에 끝낸다.
# 판이 끝나면 analyze.py --check로 버릴 판(실시간 비 < 0.9, 물체 자세 기록 없음, G8b 끼임 없음)을 가려
# <판>.discard_<시각>으로 옮기고 같은 이름으로 다시 돈다(두 번까지). 이미 있는 판 폴더는 덮어쓰지 않는다.
# --check가 0 · 3 말고 다른 끝 코드(분석 오류)면 다음 판으로 가지 않고 멈춘다.
# 끝에서(멈췄을 때도) 돈 판을 모두 analyze.py로 판정해 analysis.jsonl · judge.txt에 남긴다.
# 끝 코드: 0 모두 합격, 1 분석 오류, 4 불합격 · 판정 못 함 · 버림이 있음, 3 세 번 버린 이름이 있음.
# 빌드는 먼저: ~/gg_build/n4_static (주 세션 REPORT2 4절 명령)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=/mnt/c/Users/pjw/ros2camp/wt/n4-static
B=$HOME/gg_build/n4_static
R=${RUNS_DIR:-$HOME/gz_runs/n4_static}
DOMAIN=72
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

one() {  # $1 = 판 이름. 판 폴더를 만들고 launch, bag, mover를 돌린다
  local n=$1 out=$R/$1
  read -r scene edge watch manager fleet < <(python3 -c "import sys; sys.path.insert(0, '$HERE')
import scenes; b = scenes.board_of('$n')
print(b.scene, b.edge_every, b.watch, 'true' if b.manager else 'false', 'true' if b.fleet else 'false')")
  mkdir -p "$out" && cd "$out" || return 1
  local P=$out/fleet_params.yaml
  sed -e "s/^clean_edge_every: 0 /clean_edge_every: $edge /" -e "s/^clean_max_laps: 0 /clean_max_laps: 1 /" \
      -e "s/^clean_static_obstacle: false /clean_static_obstacle: $manager /" \
      "$W/pc/fleet_core/fleet_core/data/fleet_params.yaml" > "$P"
  grep -q "^clean_edge_every: $edge " "$P" && grep -q "^clean_max_laps: 1 " "$P" \
    && grep -q "^clean_static_obstacle: $manager " "$P" || { echo "[$n] params copy failed"; return 1; }
  local scen=$HERE/v7_cleaner_alone.yaml
  [ "$fleet" = true ] && scen=gz_v7
  t0=$(date +%s)
  echo "[$n] start $(date -Is) scene=$scene edge_every=$edge static_watch=$watch manager=$manager fleet=$fleet domain=$DOMAIN" \
    | tee "$out/run_meta.txt"
  setsid timeout -s INT -k 60 20m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:="$scen" \
      monitor:=false sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      fleet_params_file:="$P" cleaner_follow_wall:=true cleaner_static_watch:="$watch" \
      result_dir:="$out" > "$out/launch.log" 2>&1 &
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
  echo "# t_s mem_available_mb gz_rss_mb load1" > "$out/mem.txt"
  while kill -0 $lpid 2>/dev/null && kill -0 $mpid 2>/dev/null; do
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
    echo "$(( $(date +%s) - t0 )) $avail $rss $(cut -d' ' -f1 /proc/loadavg)" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$n] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"; touch "$out/MEMSTOP"; break
    fi
    sleep 10
  done
  # CPU(기준 3.5절 참고): pode3 프로세스의 누적 CPU 초(times)와 산 시간(etimes)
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

analyze() { python3 "$HERE/analyze.py" "$@"; }

# 판마다 돌리고 analyze.py --check로 버릴지 본다. 0이면 다음 판, 3이면 버리고 다시(두 번까지),
# 그 밖의 끝 코드(분석 오류)면 그 자리에서 멈춘다(끝 코드 1)
run_all() {
  local n attempt check rc status=0
  for n in "$@"; do
    for attempt in 1 2 3; do
      one "$n"
      check=$(analyze --check "$R/$n" 2>"$R/$n/check.err"); rc=$?
      echo "$n attempt $attempt rc=$rc $check" | tee -a "$R/rtf_runs.txt"
      case $rc in
        0) break ;;
        3) mv "$R/$n" "$R/$n.discard_$(date +%H%M%S)"
           if [ $attempt = 3 ]; then echo "$n: no run (three discards)" | tee -a "$R/rtf_runs.txt"; status=3; fi ;;
        *) echo "$n: analyze --check failed (rc=$rc), stopping; see $R/$n/check.err" | tee -a "$R/rtf_runs.txt"
           return 1 ;;
      esac
    done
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

# 판을 돌리고 끝에서 판정한다. 분석 오류(1)가 가장 앞서고, 그다음 판정 끝 코드, 그다음 세 번 버림(3)
boards() {
  run_all "$@"; local ran=$?
  judge_all "$@"; local judged=$?
  echo "all done $(date -Is)"
  if [ $ran = 1 ]; then return 1; fi
  if [ $judged != 0 ]; then return $judged; fi
  return $ran
}

# 시험은 RUN_BOARDS_LIB=1로 source해 위 함수만 쓴다(Gazebo · ROS 없이)
[ -z "${RUN_BOARDS_LIB:-}" ] || return 0
cd "$HOME" || exit 1
[ $# -gt 0 ] || { echo "usage: run_boards.sh <run...>|all"; exit 2; }

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_deps_ws/install/setup.bash" 2>/dev/null
source "$HOME/pinky_deps_ws/install/local_setup.bash" 2>/dev/null
source "$B/install/local_setup.bash" || { echo "no build at $B"; exit 1; }
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# launch는 자기 자식에게만 GZ_PARTITION · GZ_IP를 준다. board_mover.py가 같은 Gazebo를 찾도록 같은 값을 내보낸다
export GZ_PARTITION=fleet_gz_$DOMAIN GZ_IP=127.0.0.1
# WSL에서는 GPU로 lidar를 그린다(빠지면 실시간 비가 0.4로 떨어진 일이 있다, 12-03 c2c4 첫 배치). run_bench.sh와 같게
grep -qi microsoft /proc/version 2>/dev/null && export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
# 무거운 실행 잠금(run_bench.sh와 같은 폴더). 다른 Gazebo 작업과 겹치지 않게 판 묶음 내내 쥔다. RUN_BOARDS_LOCK= 로 끈다
LOCKD=${RUN_BOARDS_LOCK-/mnt/c/Users/pjw/ros2camp/.heavy_run.lock}
if [ -n "$LOCKD" ]; then
  until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
  echo "run_boards $$ $(date -Is)" > "$LOCKD/owner"
  trap 'rm -rf "$LOCKD"' EXIT
fi
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS

if [ "$1" = all ]; then
  set -- $(python3 -c "import sys; sys.path.insert(0, '$HERE'); import scenes
order = ['g5', 'g1', 'g2', 'g3', 'g4', 'g7', 'g8a', 'g8b', 'g6', 'ref_off']
print(' '.join(f'{g}_{i}' for g in order for i in range(1, scenes.COUNTS[g] + 1)))")
fi
for n in "$@"; do
  python3 -c "import sys; sys.path.insert(0, '$HERE'); import scenes; scenes.board_of('$n')" 2>/dev/null \
    || { echo "bad run name: $n"; exit 2; }
  [ ! -e "$R/$n" ] || { echo "run folder exists, not overwriting: $R/$n"; exit 2; }
done
if pgrep -f "gz sim" > /dev/null; then
  echo "gz sim already running; abort"; exit 1
fi
mkdir -p "$R"
{ echo "code $(git -C "$W" rev-parse HEAD 2>/dev/null || echo unknown)"; date -Is; } > "$R/code_$(date +%H%M%S).txt"

boards "$@"
exit $?
