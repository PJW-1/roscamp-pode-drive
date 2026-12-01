#!/usr/bin/env bash
# x_cross B단계 진단 실행 하나: 무거운 작업 잠금을 잡고 xcross_run.py 를 돌린다 (학습 없음).
# 사용: bash docs/rl_xcross_diag_2026-12-01/run.sh <작업 이름> <결과 폴더> [xcross_run.py 인자...]
set -u
NAME=${1:?job name}
OUT=${2:?out dir}
shift 2
HERE=$(cd "$(dirname "$0")/../.." && pwd)/learning/store_arena
PY=${PY:-/d/isaac/IsaacLab/.venv/Scripts/python.exe}
LOCK=/c/Users/pjw/ros2camp/.heavy_run.lock
QDIR=/c/Users/pjw/ros2camp/.heavy_run.queue
QNAME=rl-xcross
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
[ -e "$OUT" ] && { echo "$OUT exists: use a new folder"; exit 2; }
until [ -z "$(ls -A "$QDIR" 2>/dev/null)" ] && mkdir "$LOCK" 2>/dev/null; do
  echo "$NAME: waiting (queue: $(ls -A "$QDIR" 2>/dev/null | tr '\n' ' '); lock: $(cat "$LOCK/owner" 2>/dev/null)); retry in 30 s"
  sleep 30
done
echo "$QNAME $NAME $(date -Iseconds) (pd-rl-xcross B단계 진단)" > "$LOCK/owner"
release() { [ "$(cut -d' ' -f1-2 "$LOCK/owner" 2>/dev/null)" = "$QNAME $NAME" ] && rm -rf "$LOCK"; }
trap release EXIT
mkdir -p "$OUT"
cd /d/isaac/IsaacLab || exit 1
start=$(date +%s)
"$PY" "$HERE/xcross_run.py" --out "$OUT" --viz none "$@" < /dev/null > "$OUT/stdout.log" 2>&1
rc=$?
echo "$NAME exit=$rc wall_s=$(( $(date +%s) - start )) $(date -Iseconds)"
exit $rc
