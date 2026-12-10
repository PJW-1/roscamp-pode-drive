#!/usr/bin/env bash
# heavy_lock.sh 시험(WSL): bash test_heavy_lock.sh [/mnt/c 쪽 폴더]. 실패가 있으면 끝 코드 1.
# 두 번째 인자 폴더(drvfs) 안에 새 임시 폴더를 만들어 같은 시험을 한다: 무거운 작업 잠금 파일의 실체가 /mnt/c에 있기 때문이다.
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/heavy_lock.sh
# shellcheck disable=SC1090
. "$H"
bad=0
check() { if [ "$2" = "$3" ]; then echo "ok   $1"; else echo "FAIL $1 (want $2 got $3)"; bad=1; fi; }
C=". '$H'; heavy_lock_mine"
dirs=("$(mktemp -d)")
[ -n "${1:-}" ] && dirs+=("$(mktemp -d "$1/hl.XXXXXX")")
for T in "${dirs[@]}"; do
  L=$T/lock; touch "$L" "$T/other"; echo "== $T"
  ln -s "$T" "$T/link"
  heavy_lock_mine "$L"; check "free lock, no outer flock" 1 $?
  flock "$L" bash -c "$C '$T/link/lock'"; check "held by my flock (symlink path)" 0 $?
  flock -n "$L" bash -c "$C '$L'"; check "held by my flock -n" 0 $?
  flock "$L" bash -c "bash -c \"$C '$L'\""; check "held by a grandparent flock" 0 $?
  flock "$L" env X=1 bash -c "$C '$L'"; check "held by flock through env" 0 $?
  setsid nohup flock "$L" bash -c "$C '$L'; echo \$? > '$T/setsid.rc'" > /dev/null 2>&1; check "held by setsid nohup flock" 0 "$(cat "$T/setsid.rc")"
  flock "$L" sleep 3 & sleep 0.5
  heavy_lock_mine "$L"; check "held by another job" 1 $?
  exec 7<"$L"; bash -c "$C '$L'"; check "opened by an ancestor, held by another job" 1 $?; exec 7<&-
  flock "$T/other" bash -c "exec 7<'$L'; $C '$L'"; check "ancestor flock holds another file, this one held by another job" 1 $?
  wait
  flock -sn "$L" sleep 3 & sleep 0.5
  flock -s "$L" bash -c "$C '$L'"; check "shared locks (-sn elsewhere, -s here) are not the heavy lock" 1 $?
  flock -E 75 -s "$L" bash -c "$C '$L'"; check "shared lock after an option value" 1 $?
  wait
  flock -s "$L" bash -c "$C '$L'; r=\$?; flock -n -E 75 '$L' true; echo \$r \$? > '$T/shared.rc'"
  check "a lone shared lock is not the heavy lock" 1 "$(cut -d' ' -f1 "$T/shared.rc")"
  check "the shared lock is still held after the check" 75 "$(cut -d' ' -f2 "$T/shared.rc")"
  flock -s "$L" bash -c "$C '$L' >/dev/null; flock -s -n -E 75 '$L' true"; check "a second shared holder still fits" 0 $?
  # 물려받은 fd가 잠기지 않은 채이고 아무도 쥐지 않았으면 1이고, 잠금을 새로 잡지 않는다
  exec 9<"$L"; heavy_lock_mine "$L"; r=$?
  flock -n "$L" true; r2=$?; exec 9<&-  # fd 9를 닫기 전에 본다(닫으면 거기 걸린 잠금도 풀린다)
  check "unlocked inherited fd, nobody holds" 1 $r
  check "the lock was not taken through fd 9" 0 $r2
  heavy_lock_mine "$T/nofile"; check "missing file" 1 $?
done
for T in "${dirs[@]}"; do rm -rf "$T"; done
exit $bad
