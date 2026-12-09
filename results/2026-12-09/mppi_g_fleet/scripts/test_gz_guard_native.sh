#!/usr/bin/env bash
# gz_guard_native.sh 자체 시험(Gazebo 없이). 출처: a1207-hw results/2026-12-07/gz_guard/test_gz_guard.sh(Windows 문턱 시험을 MemAvailable로)
H=$(cd "$(dirname "$0")" && pwd)
export GZ_CHAIN=test_$$ GZ_GUARD_DIR=$(mktemp -d)
. "$H/gz_guard_native.sh"
fail=0; ok() { echo "ok   $*"; }; bad() { echo "FAIL $*"; fail=1; }
alive() { kill -0 "$1" 2>/dev/null; }
# 1. pre가 남은 판 프로세스(python3)를 정리하고, 셸(sleep)은 두고, 감시자를 띄운다
setsid python3 -c "import time; time.sleep(300)" & p1=$!
setsid sleep 300 & s1=$!
sleep 1
gz_guard_pre; rc=$?
[ $rc = 0 ] && ok "pre rc 0" || bad "pre rc $rc"
alive $p1 && bad "pre left python3 $p1" || ok "pre cleared python3"
alive $s1 && ok "pre kept sleep" || bad "pre killed sleep"
[ -n "$GZ_WATCH_PID" ] && alive "$GZ_WATCH_PID" && ok "watcher up" || bad "no watcher"
# 2. post가 판 뒤 남은 것을 정리하고 감시자를 끈다. 사슬 밖 프로세스(표지 없음)는 그대로
setsid python3 -c "import time; time.sleep(300)" & p2=$!
( unset GZ_CHAIN; exec setsid python3 -c "import time; time.sleep(300)" ) & o1=$!
sleep 1
w=$GZ_WATCH_PID; gz_guard_post; rc=$?
[ $rc = 0 ] && ok "post rc 0" || bad "post rc $rc"
alive $p2 && bad "post left python3" || ok "post cleared python3"
alive "$w" && bad "watcher still up" || ok "watcher stopped"
alive $o1 && ok "post left the outside process" || bad "post killed the outside process"
kill $o1 $s1 2>/dev/null
# 3. 판 중 감시자: 문턱을 아주 높게 주면 판 프로세스를 멈추고 memstop을 남긴다
GZ_WATCH_MB=99999999 GZ_WATCH_S=1 gz_guard_pre; rc=$?
setsid python3 -c "import time; time.sleep(300)" & p3=$!
for _ in $(seq 1 30); do sleep 1; alive $p3 || break; done
alive $p3 && bad "watcher did not stop the run" || ok "watcher stopped the run (rc pre $rc)"
ls "$GZ_GUARD_DIR"/memstop_* >/dev/null 2>&1 && ok "memstop mark" || bad "no memstop mark"
gz_guard_post >/dev/null
# 4. 메모리 모자람이 이어지면 STOP을 쓰고 75, 그 뒤 pre는 바로 75
GZ_MIN_MB=99999999 GZ_PRE_TRIES=2 GZ_PRE_WAIT_S=1 gz_guard_pre; rc=$?
[ $rc = 75 ] && ok "low memory -> 75" || bad "low memory rc $rc"
[ -e "$GZ_GUARD_DIR/STOP" ] && ok "STOP written: $(cat "$GZ_GUARD_DIR/STOP")" || bad "no STOP"
gz_guard_pre; rc=$?; [ $rc = 75 ] && ok "pre after STOP -> 75" || bad "pre after STOP rc $rc"
# 4b. 감시자가 판을 멈춘 것이 두 번이면 다음 pre가 STOP을 쓰고 75
rm -f "$GZ_GUARD_DIR/STOP"; touch "$GZ_GUARD_DIR/memstop_a"
ls "$GZ_GUARD_DIR"/memstop_* | wc -l | grep -q '^2$' || bad "test setup: expected two memstop marks"
gz_guard_pre; rc=$?; gz_guard_post >/dev/null
[ $rc = 75 ] && grep -q "same failure twice" "$GZ_GUARD_DIR/STOP" && ok "two memstops -> STOP" || bad "two memstops rc $rc"
# 4c. 감시자를 띄운 셸이 죽으면 감시자도 끝난다
rm -rf "$GZ_GUARD_DIR/STOP" "$GZ_GUARD_DIR"/memstop_*
( GZ_WATCH_S=1 gz_guard_pre >/dev/null; echo "$GZ_WATCH_PID" > "$GZ_GUARD_DIR/wpid" ); wp=$(cat "$GZ_GUARD_DIR/wpid")
for _ in $(seq 1 10); do sleep 1; alive "$wp" || break; done
if alive "$wp"; then bad "watcher outlived its shell"; kill "$wp"; else ok "watcher ended with its shell"; fi
# 4d. 표지 값이 앞부분만 같은 프로세스(다른 사슬)는 건드리지 않는다
rm -rf "$GZ_GUARD_DIR/STOP" "$GZ_GUARD_DIR"/memstop_*
GZ_CHAIN=${GZ_CHAIN}9 setsid python3 -c "import time; time.sleep(300)" & p9=$!
sleep 1; gz_guard_pre >/dev/null; gz_guard_post >/dev/null
if alive $p9; then ok "prefix-only chain mark left alone"; kill $p9; else bad "killed a process of another chain (prefix match)"; fi
# 5. 사슬 표지가 없으면 아무것도 안 함
( unset GZ_CHAIN; gz_guard_pre && gz_guard_post ) && ok "no chain -> no-op" || bad "no chain not a no-op"
# 6. Windows · sudo 명령을 부르지 않는다
grep -nE 'powershell|wsl\.exe|drop_caches|sudo' "$H/gz_guard_native.sh" | grep -v '^[0-9]*:#' && bad "Windows/sudo call left" || ok "no Windows/sudo call"
rm -rf "$GZ_GUARD_DIR"
[ $fail = 0 ] && echo "ALL OK" || echo "SOME FAILED"; exit $fail
