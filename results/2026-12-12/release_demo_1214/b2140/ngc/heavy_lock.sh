# shellcheck shell=bash
# heavy_lock_mine <잠금 파일>: 바깥 `flock <잠금 파일> 명령 ...`이 배타 잠금을 쥔 fd를 이 셸이 물려받았으면 0.
# (1) 새로 연 파일로 공유 잠금을 요청해 본다(-s -n). 잡히면 배타 잠금을 쥔 사람이 없다(비었거나 공유만): 바로 놓고 1.
# (2) 충돌하면 누군가 배타 잠금을 쥐었다. 이 셸의 fd 가운데 잠금 파일을 가리키는 것에 배타 flock -n을 걸어 성공하면
#     그 fd(열린 파일)가 쥔 쪽이다(같은 열린 파일의 같은 잠금은 그대로 성공, 남의 잠금이면 충돌). 아니면 1.
# 잠금을 새로 잡거나 공유를 배타로 바꾸는 경로는 없다((1)과 (2) 사이에 쥔 쪽이 놓는 경합에서만 (2)가 새로 잡는다).
# 커널이 판정하므로 조상 · 옵션을 추측하지 않는다. ~/ros2camp/.heavy_run.lock의 실체는 /mnt/c(drvfs) 파일이라
# 그 flock이 /proc/locks에 나오지 않아 /proc/locks는 쓰지 않는다.
heavy_lock_mine() {
  local real fd rc
  real=$(readlink -f "$1" 2>/dev/null) && [ -f "$real" ] || return 1
  flock -s -n -E 75 "$real" true 2>/dev/null; rc=$?
  [ "$rc" = 75 ] || return 1
  for fd in /proc/"$BASHPID"/fd/*; do
    [ "$(readlink "$fd" 2>/dev/null)" = "$real" ] || continue
    flock -n "${fd##*/}" 2>/dev/null && return 0
  done
  return 1
}
