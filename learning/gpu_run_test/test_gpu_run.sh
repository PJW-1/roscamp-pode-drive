#!/bin/bash
# gpu_run.sh / wsl_hold.sh 시험(Git Bash, 4분쯤). 진짜 잠금 파일은 쓰지 않는다. 사용: bash learning/gpu_run_test/test_gpu_run.sh learning
SRC=$(cd "$1" && pwd)
T=$(mktemp -d "$(cd "$(dirname "$0")" && pwd)/t.XXXX")
H=$(cd "$(dirname "$0")" && pwd)
w() { echo "/mnt/c${1#/c}"; }
export GPU_RUN_DIR=$T GPU_RUN_LOCKS="$(w "$T")/l1 $(w "$T")/l2" GPU_RUN_STALE_S=6
wslr() { MSYS_NO_PATHCONV=1 wsl -e bash "$@"; }
fail=0
check() { if eval "$2"; then echo "PASS $1"; else echo "FAIL $1"; fail=1; fi; }

# 1. 명령의 종료 코드를 내고, 깃발을 남기지 않는다
bash "$SRC/gpu_run.sh" t1 bash -c 'exit 3' > "$T/1.log" 2>&1; rc=$?
check "exit code passes through (got $rc)" '[ $rc = 3 ]'
check "no flag left" '[ -z "$(ls -A "$T" | grep gpu_hold)" ]'

# 2. 남이 잠금을 쥐고 있으면 풀릴 때까지 기다린다(남은 .held 표지가 있어도)
wslr "$(w "$H")/hold_for.sh" "$(w "$T")/l2" 12 "$(w "$T")/ready2" &
until [ -e "$T/ready2" ]; do sleep 1; done
held_until=$(( $(cat "$T/ready2") + 12 ))
export GPU_RUN_FLAG=$T/.gpu_hold.fixed
date > "$GPU_RUN_FLAG.held"   # 앞서 죽은 실행의 표지를 흉내
bash "$SRC/gpu_run.sh" t2 bash -c "date +%s > '$T/start2'" > "$T/2.log" 2>&1
unset GPU_RUN_FLAG
wait
check "waits for the other holder (start $(cat "$T/start2"), other held until $held_until)" '[ "$(cat "$T/start2")" -ge "$held_until" ]'

# 3. gpu_run이 강제로 죽어도(SIGKILL) 명령이 도는 동안은 잠금이 남고, 명령까지 끝나면 STALE s 안팎에 풀린다
bash "$SRC/gpu_run.sh" t3 bash -c "echo \$\$ > '$T/cmd3'; sleep 120 & echo \$! > '$T/sleep3'; wait" > "$T/3.log" 2>&1 &
G=$!
until grep -q holding "$T/3.log" 2>/dev/null && [ -s "$T/sleep3" ]; do sleep 1; done
kill -9 $G
sleep $((GPU_RUN_STALE_S + 6))
wslr "$(w "$H")/try_lock.sh" "$(w "$T")/l1" 1; busy=$?
check "lock kept while the command of a killed gpu_run still runs (try_lock rc $busy, 1 = busy)" '[ $busy = 1 ]'
kill -9 "$(cat "$T/cmd3")" "$(cat "$T/sleep3")" 2>/dev/null
t0=$(date +%s)
wslr "$(w "$H")/try_lock.sh" "$(w "$T")/l1" 40; got=$?
dt=$(( $(date +%s) - t0 ))
check "lock freed after the command ended too (rc $got, after $dt s)" '[ $got = 0 ] && [ $dt -le 25 ]'
sleep 3
check "the holder removed the dead run's flag" '[ -z "$(ls -A "$T" | grep "gpu_hold\.[0-9]")" ]'

# 4. 기다리는 중에 그만두면 남의 잠금이 풀리기를 기다리지 않고 곧 끝난다
wslr "$(w "$H")/hold_for.sh" "$(w "$T")/l1" 40 "$(w "$T")/ready4" &
OTHER=$!
until [ -e "$T/ready4" ]; do sleep 1; done
bash "$SRC/gpu_run.sh" t4 true > "$T/4.log" 2>&1 &
G=$!
sleep 4
t0=$(date +%s)
kill -TERM $G; wait $G 2>/dev/null
dt=$(( $(date +%s) - t0 ))
check "TERM while waiting ends within 10 s (took $dt s)" '[ $dt -le 10 ]'
check "no flag left after TERM" '[ -z "$(ls -A "$T" | grep "gpu_hold\.[0-9]")" ]'
wait $OTHER

# 5. 명령이 도는 중에 WSL 쪽이 죽으면 경고하고 잠금을 다시 잡는다
bash "$SRC/gpu_run.sh" t5 sleep 20 > "$T/5.log" 2>&1 &
G=$!
until grep -q holding "$T/5.log" 2>/dev/null; do sleep 1; done
F=$(ls "$T" | grep -m1 'gpu_hold\.[0-9].*[0-9]$')
wslr "$(w "$H")/kill_holder.sh" "$(w "$T")/$F"
sleep 8
wslr "$(w "$H")/try_lock.sh" "$(w "$T")/l1" 1; free=$?
wait $G
check "warns when the holder dies" 'grep -q WARNING "$T/5.log"'
check "locks taken again while the command runs (try_lock rc $free, 1 = busy)" '[ $free = 1 ]'

# 6. 명령이 도는 중에 TERM을 받으면 명령도 멈추고 잠금이 풀린다
bash "$SRC/gpu_run.sh" t6 bash -c "echo \$\$ > '$T/cmd6'; exec sleep 60" > "$T/6.log" 2>&1 &
G=$!
until grep -q holding "$T/6.log" 2>/dev/null && [ -s "$T/cmd6" ]; do sleep 1; done
sleep 2
kill -TERM $G; wait $G; rc=$?
kill -0 "$(cat "$T/cmd6")" 2>/dev/null; alive=$?
wslr "$(w "$H")/try_lock.sh" "$(w "$T")/l1" 10; got=$?
check "TERM while running stops the command and frees the lock (rc $rc, command alive rc $alive, lock rc $got)" '[ $alive != 0 ] && [ $got = 0 ]'
kill -9 "$(cat "$T/cmd6")" 2>/dev/null

# 7. TERM을 무시하는 명령이면 gpu_run은 15 s 뒤 끝나도 명령이 끝날 때까지 잠금을 쥔다
bash "$SRC/gpu_run.sh" t7 bash -c "trap '' TERM; echo \$\$ > '$T/cmd7'; sleep 90 & echo \$! > '$T/sleep7'; wait" > "$T/7.log" 2>&1 &
G=$!
until grep -q holding "$T/7.log" 2>/dev/null && [ -s "$T/sleep7" ]; do sleep 1; done
kill -TERM $G; wait $G
sleep $((GPU_RUN_STALE_S + 4))
wslr "$(w "$H")/try_lock.sh" "$(w "$T")/l1" 1; busy=$?
check "a command that ignores TERM keeps the lock after gpu_run ends (try_lock rc $busy, 1 = busy)" '[ $busy = 1 ] && grep -q "still running" "$T/7.log"'
kill -9 "$(cat "$T/cmd7")" "$(cat "$T/sleep7")" 2>/dev/null
wslr "$(w "$H")/try_lock.sh" "$(w "$T")/l1" 40; got=$?
check "then the lock is freed after that command ends (rc $got)" '[ $got = 0 ]'

echo "logs in $T"
exit $fail
