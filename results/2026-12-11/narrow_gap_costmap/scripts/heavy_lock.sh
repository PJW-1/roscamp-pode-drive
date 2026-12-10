# shellcheck shell=bash
# heavy_lock_mine <잠금 파일>: 이 셸이 가진 fd 가운데 그 파일을 가리키는 것(바깥 `flock <잠금 파일> 명령 ...`이 잠근 fd를
# 자식이 물려받는다)에 flock -n이 성공하면 0. flock 잠금은 열린 파일 단위라, 그 fd가 쥔 잠금이면 성공하고 남이 쥔 잠금이면
# 실패한다. 커널이 판정하므로 조상 · 옵션을 추측하지 않는다. 물려받은 fd가 없거나(바깥 flock 없음), 남이 쥐었거나(공유 잠금 포함),
# 파일이 없으면 1. 물려받은 fd가 잠기지 않은 채이고 아무도 쥐지 않았으면 그 fd로 잡고 0(이 실행이 끝날 때까지 쥔다).
# ~/ros2camp/.heavy_run.lock의 실체는 /mnt/c(drvfs) 파일이라 그 flock이 /proc/locks에 나오지 않아 /proc/locks는 쓰지 않는다.
heavy_lock_mine() {
  local real fd
  real=$(readlink -f "$1" 2>/dev/null) && [ -f "$real" ] || return 1
  for fd in /proc/"$BASHPID"/fd/*; do
    [ "$(readlink "$fd" 2>/dev/null)" = "$real" ] || continue
    flock -n "${fd##*/}" 2>/dev/null && return 0
  done
  return 1
}
