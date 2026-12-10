#!/usr/bin/env bash
# heavy_lock.sh 시험(WSL): bash test_heavy_lock.sh [/mnt/c 쪽 빈 폴더]. 실패가 있으면 끝 코드 1.
# 두 번째 인자 폴더(drvfs)에서도 같은 시험을 한다: 무거운 작업 잠금 파일의 실체가 /mnt/c에 있기 때문이다.
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/heavy_lock.sh
# shellcheck disable=SC1090
. "$H"
bad=0
check() { if [ "$2" = "$3" ]; then echo "ok   $1"; else echo "FAIL $1 (want $2 got $3)"; bad=1; fi; }
for T in "$(mktemp -d)" ${1:+"$1/hl_$$"}; do
  mkdir -p "$T"; L=$T/lock; touch "$L"; echo "== $T"
  ln -sfn "$T" "$T.link"
  heavy_lock_mine "$L"; check "free lock is not mine" 1 $?
  flock "$L" bash -c ". '$H'; heavy_lock_mine '$T.link/lock'"; check "held by my flock (symlink path)" 0 $?
  flock "$L" bash -c "bash -c \". '$H'; heavy_lock_mine '$L'\""; check "held by a grandparent flock" 0 $?
  flock "$L" sleep 3 & sleep 0.5
  heavy_lock_mine "$L"; check "held by another job" 1 $?
  wait
  exec 7<"$L"; heavy_lock_mine "$L"; check "opened by me but not locked" 1 $?; exec 7<&-
  heavy_lock_mine "$T/nofile"; check "missing file" 1 $?
  rm -rf "$T" "$T.link"
done
exit $bad
