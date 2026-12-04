#!/usr/bin/env bash
# 명령 유실 Gazebo 판(기준 4절): V0 → V2. 변형마다 gz.launch.py(v7, pode3 하나, fleet:=false)를
# 새로 띄우고 trial_gz.py를 돌린 뒤 내 프로세스 그룹만 내린다. 무거운 작업 잠금을 잡고 돈다.
# 사용:
#   tools/fpcr_bench/run_gz.sh OUT_DIR [N] [VARIANTS]
#     N         변형마다 판 수(기본 100). VARIANTS 기본 "V0 V2"
# 환경 변수: FPCR_DOMAIN(기본 62), FPCR_INSTALL(기본 ~/gg_build/fpcr-1203/install),
#            LOCK(기본 ~/ros2camp/.heavy_run.lock, 잡혀 있으면 1로 끝난다)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
OUT=$1; N=${2:-100}; VARIANTS=${3:-"V0 V2"}
INSTALL=${FPCR_INSTALL:-$HOME/gg_build/fpcr-1203/install}
LOCK=${LOCK:-$HOME/ros2camp/.heavy_run.lock}
SCEN="$REPO/results/2026-12-03/fpcr_gz/gz_v7_fpcr.yaml"
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
for V in $VARIANTS; do
  # 앞 실행 기록에 이어 붙으면 판 번호가 겹친다: 새 OUT_DIR로 돌린다
  [ -s "$OUT/$V/trials.jsonl" ] && { echo "already has trials: $OUT/$V/trials.jsonl"; exit 2; }
done
if ! mkdir "$LOCK" 2>/dev/null; then
  echo "lock busy: $LOCK"; cat "$LOCK/owner" 2>/dev/null; exit 1
fi
echo "fpcr_gz pid=$$ date=$(date -Is) script=$HERE/run_gz.sh out=$OUT n=$N" > "$LOCK/owner"
PGID=""
stop() {
  [ -z "$PGID" ] && return
  kill -INT -- "-$PGID" 2>/dev/null
  for _ in $(seq 30); do kill -0 -- "-$PGID" 2>/dev/null || { PGID=""; return; }; sleep 0.5; done
  kill -KILL -- "-$PGID" 2>/dev/null
  PGID=""
}
finish() { stop; rm -f "$LOCK/owner"; rmdir "$LOCK" 2>/dev/null; }
trap finish EXIT
trap 'exit 130' INT TERM
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/pinky_pro/install/local_setup.bash" ] && source "$HOME/pinky_pro/install/local_setup.bash"
source "$INSTALL/local_setup.bash"
set -u
export ROS_DOMAIN_ID=${FPCR_DOMAIN:-62} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] [{time}] [{name}]: {message}'
export RCUTILS_COLORIZED_OUTPUT=0 PYTHONUNBUFFERED=1
rc=0
for V in $VARIANTS; do
  D="$OUT/$V"; mkdir -p "$D"; cd "$D" || exit 2
  EXTRA=()
  [ "$V" = V2 ] && EXTRA=(fsm_follow_watch_s:=1.0 fsm_follow_resend_max:=2)
  echo "$(date -Is) $V N=$N domain $ROS_DOMAIN_ID ${EXTRA[*]}" >> "$OUT/runs.txt"
  setsid ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:="$SCEN" gui:=false rviz:=none \
    nav_log_level:=info fleet:=false result_dir:="$D/gz_result" "${EXTRA[@]}" > "$D/stack.log" 2>&1 &
  PGID=$!
  # wait_ready(로봇 IDLE 확인, 180 s 넘으면 런치를 내림)가 끝난 뒤에 판을 시작한다.
  # 먼저 로봇을 움직이면 IDLE을 못 보고 런치 전체가 내려간다
  ok=0
  for _ in $(seq 240); do
    grep -q "wait_ready-[0-9]*\]: process has finished cleanly" "$D/stack.log" && { ok=1; break; }
    grep -q "wait_ready-[0-9]*\]: process has died" "$D/stack.log" && break
    sleep 1
  done
  if [ "$ok" != 1 ]; then
    echo "$(date -Is) $V wait_ready did not finish cleanly" >> "$OUT/runs.txt"; rc=4; stop; continue
  fi
  python3 "$HERE/trial_gz.py" --out "$D/trials.jsonl" --log "$D/stack.log" --variant "$V" \
    --n "$N" 2>&1 | tee -a "$D/trial.out"
  r=${PIPESTATUS[0]}
  echo "$(date -Is) $V trial_gz.py exit $r" >> "$OUT/runs.txt"
  [ "$r" != 0 ] && rc=$r
  stop
  sleep 5
done
python3 "$HERE/analyze_gz.py" "$OUT" "$N" > "$OUT/summary_gz.txt" 2>&1
exit "$rc"
