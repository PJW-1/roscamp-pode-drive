#!/usr/bin/env bash
# R7 청소 칸 판 하나(README 0절 R7): Gazebo v7, 청소 로봇 pode3 혼자, RPP(FollowWall 없음), 가장자리 바퀴 켬, 모서리 원호 0.12.
# 사용(WSL, 무거운 작업 잠금 안, rel_gz.sh가 부른다):
#   HEAVY_LOCK_HELD=1 HEAVY_LOCK=... BUILD_DIR=<release install> R=<판 뿌리> [CLEANER_DOMAIN=88] bash cleaner_cell.sh <번호>
# 판 폴더 R/cleaner/run<번호>. 끝 코드: 0 유효한 판이 끝남(DONE), 3 무효 세 번(판정 불가), 1 설정 · precheck · 가드 멈춤
# 바탕: origin/exp/fw-gap4-2026-12-10 results/2026-12-10/fw_gap4/scripts/run_gap4.sh의 one()(파라미터 사본 sed, launch 인자,
#   참 자세 bag, 판 끝 멈춤)과 창 3의 고친 실행기 narrow_gap_costmap/scripts/h4/run_h4.sh(precheck, 메모리 가드, stop_launch,
#   무효 판 같은 번호로 두 번까지 다시). 그 둘과 다른 것:
#   - 관제 파라미터 사본: release 소스의 fleet_params.yaml에서 clean_edge_every 0→1, clean_edge_corner_radius_m 0→0.12,
#     clean_max_laps 0→1만 바꾼다(이 트리에는 clean_edge_gap_m 키가 없다). clean_max_laps 1은 이 트리의 gz.launch.py에
#     end_after_clean_laps 인자가 없어서 판 끝(CLEAN_LAPS_END)을 만들려고 더한 것이고, 시연 프로필이 쓰는 값과 같다(README 0절).
#   - launch 인자: layout:=v7 scenario:=<solo yaml> sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true
#     fleet_params_file:=<사본> result_dir:=<판 폴더>, 그리고 gz.launch.py에 있으면 end_after_clean_laps:=1, 없으면 monitor:=false
#     (아래 END_ARG 주석). cleaner_follow_wall · cleaner_follow_wall_options · lidar_near_filter · fixed_line_collision_check는
#     주지 않는다(기본값).
#   - 판 끝: launch가 스스로 끝나거나, CLEAN_LAPS_END 뒤 30 s, 시간 한도 20분, MEMSTOP이면 ros2 launch에만
#     SIGINT(stop_launch). launch 끝 코드는 판정하지 않는다(SIGINT 뒤 gz_server -11은 알려진 일).
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
I=$1
[[ $I =~ ^[1-9]$ ]] || { echo "usage: cleaner_cell.sh <run number 1..9>"; exit 1; }
: "${BUILD_DIR:?}"
SRC=$(cd "$BUILD_DIR/.." && pwd)
NGC=$SRC/results/2026-12-11/narrow_gap_costmap/scripts
# shellcheck disable=SC1091
. "$NGC/common.sh" || exit 1
DOMAIN=${CLEANER_DOMAIN:-88}
LIMIT_S=1200
END_WAIT_S=30
SCEN=$(cd "$HERE/../scenarios" && pwd)/gz_v7_cleaner_solo.yaml
LAUNCH_PY=$SRC/sim/fleet_gz_sim/launch/gz.launch.py
YAML=$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml
OUT=$R/cleaner
LOG=$OUT/cleaner_cell.log
heavy_check || exit 1
need_build || exit 1
[ -f "$SCEN" ] || { echo "no scenario $SCEN"; exit 1; }
mkdir -p "$OUT"
guard_on
# 이 트리의 gz.launch.py에 있는 인자만 준다
for a in layout scenario sim_dock_stub cleaners gui rviz fleet_record fleet_params_file result_dir; do
  grep -q "\"$a\": (" "$LAUNCH_PY" || { say "gz.launch.py has no launch argument $a: stop"; exit 1; }
done
# 판 끝: 인자 end_after_clean_laps가 있으면 그것(모니터가 바퀴를 기다림). 없으면 monitor:=false.
# 이 트리의 시나리오 모니터는 "주문이 모두 끝나고 모든 로봇이 주차 자리에 IDLE"이면 끝나는데(outcome.py _complete,
# laps.py _all_parked), 주문 없는 이 장면은 pode3이 P-1에 IDLE로 서 있는 시작 순간에 그 조건이 참이라 판이 바로 끝날 수 있다.
# 모니터는 판정(summary.json · events.csv)만 하고 이 칸의 판정은 fleet_record.jsonl과 bag의 참 자세로 한다
if grep -q '"end_after_clean_laps": (' "$LAUNCH_PY"; then END_ARG=(end_after_clean_laps:=1)
else
  grep -q '"monitor": (' "$LAUNCH_PY" || { say "gz.launch.py has neither end_after_clean_laps nor monitor: stop"; exit 1; }
  END_ARG=(monitor:=false)
fi
lpid=""; bpid=""
stop_group() {  # $1 = pgid (run_h4.sh 그대로)
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
stop_launch() {  # ros2 launch 프로세스에만 SIGINT, 60 s 안에 안 끝나면 묶음 전체(run_h4.sh 그대로)
  [ -n "$lpid" ] || return 0
  kill -INT "$lpid" 2>/dev/null
  for _ in $(seq 1 60); do kill -0 "$lpid" 2>/dev/null || return 0; sleep 1; done
  echo "[$(basename "$1")] launch still alive 60 s after SIGINT: stopping the whole group" | tee -a "$1/run_meta.txt"
  stop_group "$lpid"
}
trap 'stop_group "$bpid"; [ -n "$lpid" ] && kill -0 "$lpid" 2>/dev/null && stop_launch "${out:-$R}"; gz_guard_post > /dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
ros_env "$DOMAIN" "rel_clean_$$" || exit 1

make_params() {  # $1 = 판 폴더. 세 키만 바꾸고, 진짜 load_params로 원본과 다른 키가 그 셋뿐인지 본다
  local p=$1/fleet_params.yaml
  sed -E -e 's/^clean_edge_every: 0( |$)/clean_edge_every: 1\1/' \
         -e 's/^clean_edge_corner_radius_m: 0( |$)/clean_edge_corner_radius_m: 0.12\1/' \
         -e 's/^clean_max_laps: 0( |$)/clean_max_laps: 1\1/' "$YAML" > "$p" || return 1
  python3 - "$YAML" "$p" <<'PY'
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
a, b = asdict(load_params(sys.argv[1])), asdict(load_params(sys.argv[2]))
diff = {k: (a[k], b[k]) for k in a if a[k] != b[k]}
want = {"clean_edge_every": 1, "clean_edge_corner_radius_m": 0.12, "clean_max_laps": 1}
assert set(diff) == set(want), diff
assert all(b[k] == v for k, v in want.items()), diff
print("params diff", diff)
PY
}

one() {  # $1 = 판 폴더. 0 판이 끝남, 5 precheck, 75 가드, 1 파라미터
  local out=$1 t0 avail now laps_at sum_at rc fn ms0 ms1
  rm -rf "$out"; mkdir -p "$out"
  cd "$out" || return 1
  make_params "$out" > "$out/params_check.txt" 2>&1 || { say "params copy check failed: $(tail -n 2 "$out/params_check.txt")"; return 1; }
  precheck "$DOMAIN" > "$out/precheck.txt" 2>&1 || { say "precheck failed: $(tail -n 1 "$out/precheck.txt")"; return 5; }
  gz_guard_pre || { say "guard pre failed rc=$?"; return 75; }
  ms0=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' 2>/dev/null | wc -l)
  t0=$(date +%s)
  local args=(layout:=v7 scenario:="$SCEN" sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true
              fleet_params_file:="$out/fleet_params.yaml" "${END_ARG[@]}" result_dir:="$out")
  echo "[$(basename "$out")] start $(date -Is) build=$BUILD_DIR domain=$DOMAIN partition=$GZ_PARTITION args: ${args[*]}" | tee "$out/run_meta.txt"
  cat "$out/params_check.txt" >> "$out/run_meta.txt"
  setsid ros2 launch fleet_gz_sim gz.launch.py "${args[@]}" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode3/state /pode3/cmd_vel /pode3/sim/truth /pode3/odom /pode3/amcl_pose /pode3/plan \
      /pode3/scan /pode3/tf /pode3/tf_static /tf /tf_static > "$out/bag.log" 2>&1 &
  bpid=$!
  echo "# t_s mem_available_mb" > "$out/mem.txt"
  laps_at=; sum_at=
  while kill -0 $lpid 2>/dev/null; do
    now=$(date +%s)
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    echo "$(( now - t0 )) $avail" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$(basename "$out")] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"
      stop_launch "$out"; break
    fi
    if [ $(( now - t0 )) -ge "$LIMIT_S" ]; then
      echo "[$(basename "$out")] stop at the ${LIMIT_S} s limit" | tee -a "$out/run_meta.txt"
      stop_launch "$out"; break
    fi
    if [ -z "$laps_at" ] && grep -q '"code": "CLEAN_LAPS_END"' "$out/fleet_record.jsonl" 2>/dev/null; then
      laps_at=$now; echo "[$(basename "$out")] CLEAN_LAPS_END at $(( now - t0 ))s" | tee -a "$out/run_meta.txt"
    fi
    if [ -z "$sum_at" ] && [ -e "$out/summary.json" ]; then
      sum_at=$now; echo "[$(basename "$out")] summary.json at $(( now - t0 ))s" | tee -a "$out/run_meta.txt"
    fi
    if [ -n "$laps_at" ] && [ $(( now - laps_at )) -ge "$END_WAIT_S" ]; then
      echo "[$(basename "$out")] stop: launch still running ${END_WAIT_S} s after CLEAN_LAPS_END" | tee -a "$out/run_meta.txt"
      stop_launch "$out"; break
    fi
    if [ -n "$sum_at" ] && [ $(( now - sum_at )) -ge 30 ]; then
      echo "[$(basename "$out")] stop: launch still running 30 s after summary.json" | tee -a "$out/run_meta.txt"
      stop_launch "$out"; break
    fi
    sleep 2
  done
  wait $lpid; rc=$?
  echo "[$(basename "$out")] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  kill -0 -- "-$lpid" 2>/dev/null && echo "[$(basename "$out")] processes left in the launch group after launch ended: stopping them" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
  for fn in fleet_record.jsonl summary.json events.csv fleet_check.json; do
    if [ -s "$out/$fn" ]; then echo "[$(basename "$out")] file $fn ok"; else echo "[$(basename "$out")] file $fn MISSING"; fi
  done | tee -a "$out/run_meta.txt"
  echo "[$(basename "$out")] pode_fsm ends: died $(grep -cE 'pode_fsm_node-[0-9]+\]: process has died' "$out/launch.log"), finished cleanly $(grep -cE 'pode_fsm_node-[0-9]+\]: process has finished cleanly' "$out/launch.log")" | tee -a "$out/run_meta.txt"
  lpid=""; bpid=""
  sleep 5
  gz_guard_post >> "$out/run_meta.txt" 2>&1 || echo "guard post failed" >> "$out/run_meta.txt"
  ms1=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' 2>/dev/null | wc -l)
  [ "$ms1" -gt "$ms0" ] && echo "[$(basename "$out")] MEMSTOP by the guard watcher (memstop files $ms0 -> $ms1)" | tee -a "$out/run_meta.txt"
  cd "$OUT" || return 1
  [ -e "$GZ_GUARD_DIR/STOP" ] && return 75
  return 0
}

RUN=$OUT/run$I
say "cleaner start: run$I build=$BUILD_DIR domain=$DOMAIN partition=$GZ_PARTITION chain=$GZ_CHAIN end_arg='${END_ARG[*]}'"
[ -e "$RUN/DONE" ] && { say "run$I done before, skip"; exit 0; }
if [ -e "$RUN" ]; then
  move_aside "$RUN" aborted || { say "cannot move run$I aside: stop"; exit 1; }
  say "run$I unfinished folder moved aside"
fi
for try in 1 2 3; do
  say "run$I try $try start"
  one "$RUN"; rc=$?
  [ $rc = 0 ] || { say "run$I stopped (rc=$rc: 1 params, 5 precheck, 75 guard)"; exit 1; }
  check=$(python3 "$HERE/cleaner_judge.py" --check "$RUN" 2>"$RUN/check.err"); crc=$?
  say "run$I try $try check rc=$crc $check"
  if [ $crc = 0 ]; then date -Is > "$RUN/DONE"; say "cleaner end run$I status=0"; exit 0; fi
  move_aside "$RUN" "invalid_$try" || { say "cannot move run$I aside: stop"; exit 1; }
done
say "run$I invalid 3 times: undetermined"
exit 3
