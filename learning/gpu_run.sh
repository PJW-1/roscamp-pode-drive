#!/bin/bash
# Git Bash에서 Isaac(Windows) GPU 작업을 무거운 작업 잠금 아래에서 돌린다. 종료 코드는 명령의 것을 그대로 낸다.
# 사용: bash learning/gpu_run.sh <소유자 글> <명령...>
#
# 12-14부터 C:/Users/pjw/ros2camp/.heavy_run.lock은 WSL Gazebo 판이 flock으로 쥐는 빈 파일이라, run_train.sh의
# `mkdir $LOCK` 잠금은 영영 잡히지 않는다(같은 이름의 파일이 있어 mkdir가 늘 실패). 그래서 WSL 프로세스 하나
# (wsl_hold.sh)가 Gazebo와 같은 잠금 둘(.heavy_run.lock, .heavy_run.lock2)을 flock으로 쥐고 있는 동안에만 명령을 돌린다.
# - 깃발 파일 <폴더>/.gpu_hold.<pid>.<초>.<난수>가 살아 있는(mtime이 STALE s 안에 바뀐) 동안 WSL 쪽이 잠금을 쥔다.
#   잠금을 기다리는 동안은 이 스크립트가, 명령이 시작된 뒤에는 명령이 살아 있는 동안 도는 심장 박동이 깃발을 touch한다.
#   그래서 이 스크립트가 강제로 죽어도(SIGKILL) 명령이 도는 동안은 잠금이 남고, 명령까지 끝나면 STALE s(기본 30) 뒤 풀린다.
# - 명령이 도는 동안 WSL 쪽이 죽으면(WSL 재시작 등) 경고를 내고 잠금을 다시 잡는다. 그 몇 초 사이 다른 작업이 잠금을
#   잡았으면 이 명령은 잠금 없이 계속 돈다(경고만 남는다). 학습을 잃지 않으려고 명령을 멈추지 않는다.
# - Ctrl-C나 TERM으로 멈추면 명령에 TERM을 보내고 15 s까지 기다린다. 그래도 명령이 돌면 잠금을 쥔 채 끝나고, 잠금은
#   명령이 끝난 뒤 풀린다. 명령이 띄운 Windows 프로세스(python.exe 등)가 명령보다 오래 남으면 그때는 잠금이 먼저 풀린다.
# - 남는 틈: (1) 이 스크립트가 강제로 죽고 명령도 끝난 뒤 5 s 안에 같은 PID를 다른 프로세스가 받으면, 그 프로세스가
#   끝날 때까지 심장 박동이 이어진다. (2) 명령을 띄운 직후 심장 박동을 시작하기 전의 아주 짧은 사이에 이 스크립트가
#   강제로 죽으면, 명령이 도는 중에도 STALE s 뒤 잠금이 풀린다.
# 시험(Git Bash, 4분쯤): bash learning/gpu_run_test/test_gpu_run.sh learning
# 시험용 환경 변수: GPU_RUN_DIR(깃발 폴더), GPU_RUN_LOCKS(WSL 경로 잠금 파일 둘), GPU_RUN_STALE_S, GPU_RUN_FLAG(깃발 이름).
OWNER=$1
shift
HERE=$(cd "$(dirname "$0")" && pwd)
DIR=${GPU_RUN_DIR:-/c/Users/pjw/ros2camp}
LOCKS=${GPU_RUN_LOCKS:-"/mnt/c/Users/pjw/ros2camp/.heavy_run.lock /mnt/c/Users/pjw/ros2camp/.heavy_run.lock2"}
STALE=${GPU_RUN_STALE_S:-30}
FLAG=${GPU_RUN_FLAG:-$DIR/.gpu_hold.$$.$(date +%s).$RANDOM}
wsl_path() { echo "/mnt/c${1#/c}"; }
HOLD= CMD= BEAT=
hold() {
  # shellcheck disable=SC2086
  MSYS_NO_PATHCONV=1 wsl -e bash "$(wsl_path "$HERE")/wsl_hold.sh" "$(wsl_path "$FLAG")" "$STALE" $LOCKS &
  HOLD=$!
}
beat() {  # 명령이 살아 있는 동안 5 s마다 깃발을 touch한다(이 스크립트가 죽어도 이어짐)
  ( while [ -e "$FLAG" ] && kill -0 $CMD 2>/dev/null; do touch "$FLAG" 2>/dev/null; sleep 5; done ) &
  BEAT=$!
}
cleanup() {
  if [ -n "$CMD" ] && kill -0 $CMD 2>/dev/null; then
    kill $CMD 2>/dev/null
    for _ in $(seq 15); do kill -0 $CMD 2>/dev/null || break; sleep 1; done
    if kill -0 $CMD 2>/dev/null; then
      # 명령이 아직 돈다: 깃발과 심장 박동을 남겨 명령이 끝날 때까지 잠금을 쥔다
      echo "gpu_run: the command (pid $CMD) is still running; the locks stay held until it ends" >&2
      return
    fi
  fi
  rm -f "$FLAG"
  [ -n "$BEAT" ] && kill $BEAT 2>/dev/null
  [ -n "$HOLD" ] && wait $HOLD 2>/dev/null
  rm -f "$FLAG.held"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
rm -f "$FLAG.held"  # 앞서 죽은 실행이 남긴 표지를 믿지 않는다
echo "$OWNER $(date -Iseconds)" > "$FLAG"
hold
until [ -e "$FLAG.held" ]; do
  kill -0 $HOLD 2>/dev/null || { echo "gpu_run: lock holder ended before holding" >&2; exit 1; }
  touch "$FLAG"
  sleep 2
done
echo "gpu_run: holding the heavy-run locks for: $OWNER"
"$@" &
CMD=$!
beat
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
