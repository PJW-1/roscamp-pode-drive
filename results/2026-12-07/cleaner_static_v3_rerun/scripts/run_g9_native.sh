#!/usr/bin/env bash
# G9 재판(12-07 오후, 학원 PC 네이티브): 12-06 판 스크립트 run_boards.sh를 판 하나씩 부른다.
# 판 명령 · 인자 · 판정 도구(analyze.py) · 기준은 results/2026-12-06/cleaner_static_v3_gz/scripts 그대로.
# 옮긴 것: 빌드 · 판 폴더 · 도메인(71)을 환경 변수로, 무거운 실행 잠금 대신 학원 gz.lock(flock),
# 판마다 precheck · free -m · GPU 기록, 같은 실패 두 번이면 그 장면의 남은 판을 띄우지 않음.
# 판을 다 돌면(결과 무관) 차례 파일이 G9일 때만 G9b로 넘긴다. 설정 · precheck로 멈추면 넘기지 않는다(고쳐 다시 돈다).
#   bash run_g9_native.sh [판 이름...]   (없으면 PLAN.md의 10판)
# ROS setup 스크립트가 빈 변수를 읽으므로 set -u를 쓰지 않는다
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
S=$W/results/2026-12-06/cleaner_static_v3_gz/scripts
A=/home/ane/ros2camp/academy_1207_pm
DOM=71
export BUILD_DIR=$A/ws_g9 RUNS_DIR=/home/ane/gz_runs/a1207pm/g9 RUN_BOARDS_LOCK= RUN_BOARDS_DOMAIN=$DOM
R=$RUNS_DIR
mkdir -p "$R"
LOG=$R/wrapper.log
RUNS=("$@")
[ ${#RUNS[@]} -gt 0 ] || RUNS=(v5_1 v3_1 v3_2 v3_3 v7_1 v7_2 v7_3 v2_1 v1_1 v8b_1)

pass_turn() {
  if grep -qx G9 "$A/gz_turn"; then echo G9b > "$A/gz_turn"; echo "gz_turn -> G9b $(date -Is)" | tee -a "$LOG"; fi
}
log() { echo "$*" | tee -a "$LOG"; }

source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_deps_ws/install/local_setup.bash" 2>/dev/null
source "$BUILD_DIR/install/local_setup.bash" || exit 1  # 판정 도구가 fleet_core · rosbag2_py를 읽는다
source "$A/simenv.sh" "$DOM" || exit 1
declare -A failed_of stopped
log "== G9 native start $(date -Is) code $(git -C "$W" rev-parse HEAD) runs ${RUNS[*]}"
for n in "${RUNS[@]}"; do
  g=${n%_*}
  if [ -n "${stopped[$g]:-}" ]; then log "[$n] skipped: $g stopped (same failure twice: ${stopped[$g]})"; continue; fi
  until [ "$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)" -ge 3000 ]; do
    log "[$n] waiting for memory: $(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo) MB"; sleep 30
  done
  {
    echo "[$n] pre $(date -Is)"
    free -m
    nvidia-smi --query-gpu=name,driver_version --format=csv
    echo "render env: $(env | grep -E '^(LIBGL|GALLIUM|MESA|__GLX|__NV|DISPLAY|WAYLAND|QT_QPA|OGRE|GZ_)' | tr '\n' ' ')"
  } >> "$LOG" 2>&1
  "$A/precheck.sh" "$DOM" >> "$LOG" 2>&1; rc=$?
  if [ $rc != 0 ]; then log "[$n] precheck rc=$rc: stop"; exit 1; fi
  log "[$n] run start $(date -Is)"
  flock "$A/gz.lock" bash "$S/run_boards.sh" "$n" >> "$LOG" 2>&1; rc=$?
  log "[$n] run_boards rc=$rc $(date -Is)"
  case $rc in 0|4|3) ;; *) log "[$n] run_boards stopped (rc=$rc): stop"; exit 1 ;; esac
  [ -d "$R/$n" ] || { log "[$n] no run folder"; continue; }
  # 같은 실패 두 번: 판정 도구가 틀렸다고 낸 항목 묶음이 같은 장면 앞 판과 같다
  fails=$(python3 "$S/analyze.py" "$R/$n" --json "$R/$n/judge_one.jsonl" >/dev/null 2>"$R/$n/judge_one.err"; \
          python3 -c "import json,sys; r=json.loads(open(sys.argv[1]).readline()); \
print(','.join(sorted(k for k, v in r.get('checks', {}).items() if v is False)))" "$R/$n/judge_one.jsonl")
  log "[$n] failed checks: ${fails:-none}"
  if [ -n "$fails" ]; then
    for prev in ${failed_of[$g]:-}; do
      [ "$prev" = "$fails" ] && stopped[$g]=$fails
    done
    failed_of[$g]="${failed_of[$g]:-} $fails"
  fi
done
# 모든 판을 같은 도구로 한 번에 판정(run_boards.sh judge_all과 같은 출력)
dirs=()
for n in "${RUNS[@]}"; do [ -d "$R/$n" ] && [ ! -e "$R/$n/PARAMSTOP" ] && dirs+=("$R/$n"); done
if [ ${#dirs[@]} -gt 0 ]; then
  python3 "$S/analyze.py" "${dirs[@]}" --json "$R/analysis.jsonl" > "$R/judge.txt" 2> "$R/judge.err"
  log "judged ${#dirs[@]} runs rc=$? -> $R/analysis.jsonl"
  cat "$R/judge.txt" >> "$LOG"
fi
log "== G9 native end $(date -Is)"
pass_turn
