# shellcheck shell=bash
# heavy_lock_mine <잠금 파일>: 지금 셸이나 그 조상 프로세스가 그 파일을 열고 있고(flock 파일 명령 ...), 잠금이 쥐어져 있으면 0.
# 남이 쥔 잠금(조상이 열지 않음), 아무도 쥐지 않은 잠금, 없는 파일은 1.
# ~/ros2camp/.heavy_run.lock의 실체는 /mnt/c(drvfs) 파일이라 그 flock이 /proc/locks에 나오지 않는다. 그래서 쥔 프로세스를
# /proc/locks로 찾지 않고, 조상의 열린 파일로 찾는다. 조상이 열었는데 잠금이 비어 있으면 flock -n이 잠깐 잡았다 놓고 1을 낸다.
heavy_lock_mine() {
  local real p fd found=""
  real=$(readlink -f "$1" 2>/dev/null) && [ -f "$real" ] || return 1
  p=$BASHPID
  while [ -z "$found" ] && [ -n "$p" ] && [ "$p" -gt 1 ]; do
    for fd in /proc/"$p"/fd/*; do
      [ "$(readlink "$fd" 2>/dev/null)" = "$real" ] && { found=$p; break; }
    done
    p=$(sed 's/.*) //' "/proc/$p/stat" 2>/dev/null | cut -d' ' -f2)
  done
  [ -n "$found" ] || return 1
  ! flock -n "$real" true
}
