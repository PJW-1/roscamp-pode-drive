#!/bin/bash
# Git Bash에서 Isaac(Windows) GPU 작업을 무거운 작업 잠금 아래에서 돌린다. 종료 코드는 명령의 것을 그대로 낸다.
# 사용: bash learning/gpu_run.sh <소유자 글> <명령...>
#
# 12-14부터 C:/Users/pjw/ros2camp/.heavy_run.lock은 WSL Gazebo 판이 flock으로 쥐는 빈 파일이라, run_train.sh의
# `mkdir $LOCK` 잠금은 영영 잡히지 않는다(같은 이름의 파일이 있어 mkdir가 늘 실패). 그래서 WSL 프로세스 하나
# (wsl_hold.sh)가 Gazebo와 같은 잠금 둘(.heavy_run.lock, .heavy_run.lock2)을 flock으로 쥐고 있는 동안에만 명령을 돌린다.
# - 깃발 파일 <폴더>/.gpu_hold.<pid>.<초>.<난수>가 살아 있는 동안 WSL 쪽이 잠금을 쥔다. 이 스크립트가 5 s마다 깃발을
#   touch하고, 강제로 죽어 touch가 STALE s(기본 30) 동안 멈추면 WSL 쪽이 잠금을 놓는다.
# - 명령이 도는 동안 WSL 쪽이 죽으면(WSL 재시작 등) 경고를 내고 잠금을 다시 잡는다. 그 사이 다른 작업이 잠금을
#   잡았으면 이 명령은 잠금 없이 계속 돈다(경고만 남는다).
# - Ctrl-C나 TERM으로 멈추면 명령도 멈추려 한다. 다만 명령이 띄운 Windows 프로세스(python.exe 등)는 남을 수 있다.
# 시험용 환경 변수: GPU_RUN_DIR(깃발 폴더), GPU_RUN_LOCKS(WSL 경로 잠금 파일 둘), GPU_RUN_STALE_S, GPU_RUN_FLAG(깃발 이름).
OWNER=$1
shift
HERE=$(cd "$(dirname "$0")" && pwd)
DIR=${GPU_RUN_DIR:-/c/Users/pjw/ros2camp}
LOCKS=${GPU_RUN_LOCKS:-"/mnt/c/Users/pjw/ros2camp/.heavy_run.lock /mnt/c/Users/pjw/ros2camp/.heavy_run.lock2"}
STALE=${GPU_RUN_STALE_S:-30}
FLAG=${GPU_RUN_FLAG:-$DIR/.gpu_hold.$$.$(date +%s).$RANDOM}
wsl_path() { echo "/mnt/c${1#/c}"; }
rm -f "$FLAG.held"  # 앞서 죽은 실행이 남긴 표지를 믿지 않는다
echo "$OWNER $(date -Iseconds)" > "$FLAG"
ME=$$
HOLD= CMD= BEAT=
beat() {  # 5 s마다 깃발을 touch한다. 이 스크립트가 죽으면 멈춘다
  ( while [ -e "$FLAG" ] && kill -0 $ME 2>/dev/null; do touch "$FLAG" 2>/dev/null; sleep 5; done ) &
  BEAT=$!
}
beat
hold() {
  # shellcheck disable=SC2086
  MSYS_NO_PATHCONV=1 wsl -e bash "$(wsl_path "$HERE")/wsl_hold.sh" "$(wsl_path "$FLAG")" "$STALE" $LOCKS &
  HOLD=$!
}
cleanup() {
  rm -f "$FLAG"
  kill $BEAT 2>/dev/null
  [ -n "$CMD" ] && kill $CMD 2>/dev/null
  [ -n "$HOLD" ] && wait $HOLD 2>/dev/null
  rm -f "$FLAG.held"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
hold
until [ -e "$FLAG.held" ]; do
  kill -0 $HOLD 2>/dev/null || { echo "gpu_run: lock holder ended before holding" >&2; exit 1; }
  sleep 2
done
echo "gpu_run: holding the heavy-run locks for: $OWNER"
"$@" &
CMD=$!
while kill -0 $CMD 2>/dev/null; do
  if ! kill -0 $HOLD 2>/dev/null; then
    echo "gpu_run: WARNING lock holder ended while the command runs ($(date -Iseconds)); taking the locks again" >&2
    rm -f "$FLAG.held"
    # 심장 박동이 늦어 WSL 쪽이 깃발을 지우고 끝났을 수도 있다: 깃발과 심장 박동을 되살린 뒤 다시 잡는다
    [ -e "$FLAG" ] || echo "$OWNER $(date -Iseconds) (again)" > "$FLAG"
    kill -0 $BEAT 2>/dev/null || beat
    hold
  fi
  sleep 2
done
wait $CMD
RC=$?
CMD=
exit $RC
