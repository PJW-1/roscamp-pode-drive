#!/usr/bin/env bash
# check_log.sh 시험: 가짜 기록으로 종료 코드를 본다. 사용: bash test_check_log.sh
here=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
nav() { for r in pode1 pode2 pode3; do
  printf '[component_container_isolated-1] [INFO] [1.0] [%s.lifecycle_manager_navigation]: \033[34m\033[1mManaged nodes are active\033[0m\033[0m\n' "$r"; done; }
nav > "$tmp/cut.log"  # 세 대 켜졌지만 wait_ready 판정 전에 잘림
{ nav; echo "[wait_ready-9] [INFO] [2.0] [wait_ready]: all robots IDLE: ['pode1', 'pode2', 'pode3']"; } > "$tmp/full.log"
{ nav; echo "[wait_ready-9] [ERROR] [2.0] [wait_ready]: robots not IDLE after 180 s: {}"; } > "$tmp/notidle.log"
fail=0
check() {  # 기대 종료 코드, 인자...
  want=$1; shift
  bash "$here/check_log.sh" "$@" > /dev/null; got=$?
  if [ "$got" = "$want" ]; then echo "ok   $want  $*"; else echo "FAIL want $want got $got  $*"; fail=1; fi
}
check 1 --expect 3 --idle "$tmp/cut.log"
check 0 --expect 3 --idle "$tmp/full.log"
check 0 --idle --expect 3 "$tmp/full.log"
check 1 --expect 3 --idle "$tmp/notidle.log"
check 0 --expect 3 "$tmp/cut.log"  # 한 대(one_pode)처럼 --idle 없이는 IDLE 줄을 보지 않는다
check 1 --expect 3 --idle "$tmp/full.log" "$tmp/cut.log"  # 여럿 중 하나라도 없으면 FAIL
exit $fail
