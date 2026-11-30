#!/usr/bin/env bash
# 갈래 여럿을 다른 도메인에서 동시에 한 조건씩 잰다. 바퀴 × 조건 순서로 돈다.
# 사용: BAG=<bag> OUT_DIR=<폴더> rounds.sh <바퀴 수> "<조건들>" <라벨>=<install>:<도메인> ...
#   예: rounds.sh 3 "stop drive drive_nofb" main=/x/install_cpu:81 p1=/y/install_cpu:82
# 조건마다 시작 전에 load와 Gazebo가 도는지 적는다(읽기만 한다).
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
MEASURE="$HERE/../pode_fsm_cpu_2026-11-25/measure.sh"
N=$1; CONDS=$2; shift 2
: "${BAG:?}" "${OUT_DIR:?}"
mkdir -p "$OUT_DIR"
LOG="$OUT_DIR/rounds.txt"
for r in $(seq 1 "$N"); do
  for c in $CONDS; do
    { echo "== r$r $c $(date +%T) load $(cut -d' ' -f1-3 /proc/loadavg)"
      echo "gz: $(pgrep -f 'gz sim' | wc -l) processes"; } | tee -a "$LOG"
    pids=()
    for spec in "$@"; do
      label=${spec%%=*}; rest=${spec#*=}; inst=${rest%:*}; dom=${rest##*:}
      CONDITION=$c START_S=${START_S:-820} ROS_DOMAIN_ID=$dom \
        bash "$MEASURE" "$inst" "r${r}_${c}_${label}" "${SECS:-60}" \
        > "$OUT_DIR/r${r}_${c}_${label}.out" 2>&1 &
      pids+=($!)
    done
    wait "${pids[@]}"
    cat "$OUT_DIR"/r"${r}"_"${c}"_*.out | tee -a "$LOG"
    echo "   end $(date +%T) load $(cut -d' ' -f1-3 /proc/loadavg)" | tee -a "$LOG"
  done
done
