# shellcheck shell=bash
# heavy_lock_mine <잠금 파일>: 지금 셸의 조상 가운데 `flock [옵션] <잠금 파일> 명령 ...`(배타 잠금) 프로세스가 있고 그 잠금이
# 쥐어져 있으면 0. flock(1)은 잠금을 쥔 뒤에만 명령을 띄우므로, 살아 있는 조상 flock이 그 파일을 열고 있으면 그것이 쥔 것이다.
# 남이 쥔 잠금(조상 flock 없음), 조상이 열기만 한 파일, 공유(-s) 잠금, 아무도 쥐지 않은 잠금, 없는 파일, flock 오류는 1.
# ~/ros2camp/.heavy_run.lock의 실체는 /mnt/c(drvfs) 파일이라 그 flock이 /proc/locks에 나오지 않아 /proc/locks로 찾지 않는다.
# 마지막 확인(flock -n)은 잠금이 비어 있으면 잠깐 잡았다 놓는다.
heavy_flock_exclusive() {  # $1 = PID. 그 flock(1)의 옵션(파일 이름 앞)에 공유 · 풀기가 없으면 0
  local a
  while IFS= read -r -d '' a; do
    case $a in
      flock|*/flock) ;;
      -s|--shared|-u|--unlock) return 1 ;;
      -*) ;;
      *) return 0 ;;  # 처음 나온 옵션 아닌 인자 = 잠금 파일(뒤는 명령)
    esac
  done < "/proc/$1/cmdline"
  return 1
}
heavy_lock_mine() {
  local real p fd found="" rc
  real=$(readlink -f "$1" 2>/dev/null) && [ -f "$real" ] || return 1
  p=$BASHPID
  while [ -z "$found" ] && [ -n "$p" ] && [ "$p" -gt 1 ]; do
    if [ "$(cat "/proc/$p/comm" 2>/dev/null)" = flock ] && heavy_flock_exclusive "$p" 2>/dev/null; then
      for fd in /proc/"$p"/fd/*; do
        [ "$(readlink "$fd" 2>/dev/null)" = "$real" ] && { found=$p; break; }
      done
    fi
    p=$(sed 's/.*) //' "/proc/$p/stat" 2>/dev/null | cut -d' ' -f2)
  done
  [ -n "$found" ] || return 1
  flock -n -E 75 "$real" true 2>/dev/null; rc=$?
  [ "$rc" = 75 ]
}
