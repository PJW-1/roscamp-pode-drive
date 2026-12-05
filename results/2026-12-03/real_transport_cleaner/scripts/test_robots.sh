#!/usr/bin/env bash
# robots.sh · md5_check.sh 시험: 가짜 ssh가 로봇마다 임시 HOME에서 원격 명령을 돌린다(로봇 · 네트워크 안 씀)
#   test_robots.sh [검사할 robots.sh]
set -uo pipefail
here=$(dirname "$(readlink -f "$0")")
target=$(readlink -f "${1:-$here/robots.sh}")
root=$(mktemp -d)
# 정리: 작업 폴더가 이 시험의 임시 폴더 안인 프로세스만 죽인다
cleanup() {
  local d p
  for d in /proc/[0-9]*; do
    p=${d#/proc/}
    [ "$p" -gt 1 ] && [[ $(readlink "$d/cwd" 2>/dev/null) == "$root"/* ]] && kill -KILL "$p" 2>/dev/null
  done
  chmod -R u+w "$root" 2>/dev/null; rm -rf -- "$root"
}
trap cleanup EXIT
mkdir -p "$root/bin"
cat > "$root/bin/ssh" <<'EOF'
#!/usr/bin/env bash
host=${*: -2:1}; cmd=${*: -1}; h=${host#pinky@}
[ "$h" = "${FAKE_DOWN:-}" ] && { echo "ssh: connect to host $h: No route to host" >&2; exit 255; }
HOME="$FAKE_ROOT/$h" exec bash -c "$cmd"
EOF
# 가짜 ros2: /<ns>/state를 $FAKE_ROOT/state_<ns> 파일에서 읽는다(없으면 IDLE). 값이 IDLE이면 order에 "idle <ns>"를 남긴다
cat > "$root/bin/ros2" <<'EOF'
#!/usr/bin/env bash
ns=${3#/}; ns=${ns%%/*}; st=$(cat "$FAKE_ROOT/state_$ns" 2>/dev/null || echo IDLE)
if [ "$st" = IDLE ]; then echo "idle $ns" >> "$FAKE_ROOT/order"; fi
printf 'state: %s\nreason: x\n---\n' "$st"
EOF
chmod +x "$root/bin/ssh" "$root/bin/ros2"
H=(192.168.0.200 192.168.0.201 192.168.0.202)
setup() {  # 로봇 셋의 가짜 실행 묶음을 새로 만든다
  local h k
  rm -f "$root/order" "$root"/state_*
  chmod -R u+w "$root"/192.168.* 2>/dev/null
  for h in "${H[@]}"; do
    k="$root/$h/nav2fleet_real"
    rm -rf "${k:?}"; mkdir -p "$k/logs"
    printf '#!/usr/bin/env bash\ncd "$(dirname "$0")"; [ -e fail_stop ] && exit 1; rm -f logs/started; echo stopped\n' > "$k/stop.sh"
    printf '#!/usr/bin/env bash\ncd "$(dirname "$0")"; [ -e fail_start ] && exit 1; sleep "${FAKE_START_DELAY:-0}"; touch logs/started logs/start_ran; echo "start $1" >> "$FAKE_ROOT/order"; echo started\n' > "$k/start.sh"
    printf '#!/usr/bin/env bash\ncd "$(dirname "$0")"; [ "$1" = start ] && { touch logs/bag_waiting; sleep "${FAKE_BAG_DELAY:-0}"; }; exit 0\n' > "$k/bag_record.sh"
    # 실물에서 본 것처럼 SIGINT를 무시하는 로거
    printf 'import signal, time\nsignal.signal(signal.SIGINT, signal.SIG_IGN)\nwhile True:\n    time.sleep(0.2)\n' > "$k/cpu_log.py"
    chmod +x "$k"/*.sh
  done
}
run() { PATH="$root/bin:$PATH" FAKE_ROOT="$root" IDLE_POLL=0.2 bash "$target" "$@"; }
fails=0
check() {  # 이름 조건(0이면 통과)
  if [ "$2" = 0 ]; then echo "통과: $1"; else echo "실패: $1"; fails=$((fails + 1)); fi
}
none_started() { local h; for h in "${H[@]}"; do [ -e "$root/$h/nav2fleet_real/logs/started" ] && return 1; done; return 0; }
k1=$root/192.168.0.200/nav2fleet_real k2=$root/192.168.0.201/nav2fleet_real

# 1. 한 대의 stop.sh가 실패하면 stop 전체가 실패한다
setup; touch "$k2/fail_stop"
run stop > "$root/out" 2>&1; rc=$?
check "stop.sh 실패를 알린다(rc $rc)" "$([ $rc != 0 ] && echo 0 || echo 1)"

# 2. 한 대에 ssh가 닿지 않으면 stop 전체가 실패한다
setup
FAKE_DOWN=192.168.0.201 run stop > "$root/out" 2>&1; rc=$?
check "ssh 실패를 알린다(rc $rc)" "$([ $rc != 0 ] && echo 0 || echo 1)"

# 3. 한 대의 start.sh가 실패하면 start 전체가 실패한다
setup; touch "$k2/fail_start"
run start t3 > "$root/out" 2>&1; rc=$?
check "start 실패를 알린다(rc $rc)" "$([ $rc != 0 ] && echo 0 || echo 1)"
run stop > /dev/null 2>&1

# 4. bag 준비를 기다리는 동안 stop하면 세 대 모두 출발하지 않는다
setup
FAKE_BAG_DELAY=2 PARALLEL=1 run start t4 > "$root/out4" 2>&1 & sp=$!
sleep 0.7; w=$(ls "$root"/192.168.*/nav2fleet_real/logs/bag_waiting 2>/dev/null | wc -l)
run stop > /dev/null 2>&1; src=$?; wait $sp; rc=$?
check "bag 대기 중 비상 정지 뒤 출발 안 함(대기 $w대, start rc $rc, stop rc $src)" \
  "$([ "$w" = 3 ] && [ $rc != 0 ] && [ $src = 0 ] && none_started && [ "$(grep -c '출발하지 않음' "$root/out4")" = 3 ] && echo 0 || echo 1)"

# 5. start.sh가 도는 동안 stop하면 stop이 돌아왔을 때 세 대 모두 내려가 있다
setup
FAKE_START_DELAY=2 PARALLEL=1 run start t5 > "$root/out5" 2>&1 & sp=$!
sleep 0.7; run stop > /dev/null 2>&1; src=$?
before=$(ls "$root"/192.168.*/nav2fleet_real/logs/start_ran 2>/dev/null | wc -l); down=$(none_started && echo 0 || echo 1)
wait $sp; after=$(ls "$root"/192.168.*/nav2fleet_real/logs/start_ran 2>/dev/null | wc -l)
# stop이 돌아온 뒤에 start.sh가 끝난 로봇이 없어야 한다(before = after)
check "start.sh 중 비상 정지가 돌아오면 다 내려가 있고 그 뒤 출발 없음(stop rc $src, start.sh 끝 $before → $after)" \
  "$([ $src = 0 ] && [ "$down" = 0 ] && [ "$before" = "$after" ] && none_started && echo 0 || echo 1)"

# 6. 정지 표시를 못 만들면 stop이 실패한다
setup; chmod a-w "$k2/logs"
run stop > "$root/out" 2>&1; rc=$?
chmod u+w "$k2/logs"
check "정지 표시 실패를 알린다(rc $rc)" "$([ $rc != 0 ] && echo 0 || echo 1)"

# 7. SIGINT를 무시하는 cpu_log도 stop이 멈춘다
setup
run start t7 > /dev/null 2>&1
p=$(cat "$k1/logs/cpu.pid" 2>/dev/null)
run stop > "$root/out" 2>&1; rc=$?
sleep 0.3
check "cpu_log를 멈춘다(pid ${p:-없음}, rc $rc)" "$([[ $p =~ ^[1-9][0-9]*$ ]] && ! kill -0 "$p" 2>/dev/null && [ $rc = 0 ] && echo 0 || echo 1)"

# 8. cpu.pid가 남의 프로세스를 가리키면(명령줄에 cpu_log.py가 끼어 있어도) 신호를 보내지 않는다
setup
for a in plain other_cpu_log.py; do
  # 백그라운드에서도 SIGINT · SIGTERM에 죽도록 기본 처리로 되돌린 남의 프로세스
  (cd "$root" && exec python3 -c 'import signal, time; signal.signal(signal.SIGINT, signal.SIG_DFL); time.sleep(30)' "$a") & other=$!
  sleep 0.3; echo $other > "$k1/logs/cpu.pid"
  run stop > /dev/null 2>&1
  check "남의 PID에 신호 안 보냄($a)" "$(kill -0 $other 2>/dev/null && echo 0 || echo 1)"
  kill $other 2>/dev/null
done

# 9. 우리 녹화기가 없으면 status가 세 대 모두 '없음'이라 한다(자기 명령줄이나 PC의 다른 녹화기에 걸리지 않음)
setup
run status > "$root/out" 2>&1; rc=$?
check "status bag 판정이 남의 명령줄에 걸리지 않음(rc $rc)" "$([ $rc = 0 ] && [ "$(grep -c 'bag 없음' "$root/out")" = 3 ] && echo 0 || echo 1)"

# 10. 우리 녹화기(작업 폴더 · bag 인자가 맞음)가 돌면 '돎'이라 한다
setup
(cd "$k1" && exec python3 -c 'import time; time.sleep(30)' -o bags/t10) & rec=$!
echo "$rec t10" > "$k1/logs/bag.pid"; sleep 0.3
run status > "$root/out" 2>&1
check "status가 우리 녹화기를 찾는다" "$(grep -q '\[pode1\].*bag 돎' "$root/out" && echo 0 || echo 1)"
kill $rec 2>/dev/null

# 13. 기본 start는 한 대씩: pode2 → pode1 → pode3, 앞 로봇이 IDLE이 된 뒤에 다음을 켠다(pode2는 처음에 STARTING)
setup; echo STARTING > "$root/state_pode2"
( sleep 1; echo IDLE > "$root/state_pode2" ) > /dev/null 2>&1 &
run start t13 > "$root/out" 2>&1; rc=$?
got=$(grep -E '^(start|idle) ' "$root/order" | uniq | tr '\n' ',')
check "start가 한 대씩 IDLE을 기다려 순서대로 켠다(rc $rc, $got)" \
  "$([ $rc = 0 ] && [ "$got" = 'start pode2,idle pode2,start pode1,idle pode1,start pode3,idle pode3,' ] && echo 0 || echo 1)"
run stop > /dev/null 2>&1

# 14. 앞 로봇이 시간 안에 IDLE이 안 되면 뒤 로봇은 켜지 않고 0이 아닌 값으로 끝나며, 켠 로봇은 그대로 둔다
setup; echo STARTING > "$root/state_pode2"
IDLE_TIMEOUT=2 run start t14 > "$root/out" 2>&1; rc=$?
check "IDLE 시간 초과면 뒤 로봇을 안 켜고 실패하며 앞 로봇은 그대로(rc $rc)" \
  "$([ $rc != 0 ] && [ -e "$k2/logs/started" ] && [ ! -e "$k1/logs/started" ] && [ ! -e "$root/192.168.0.202/nav2fleet_real/logs/started" ] \
     && grep -q '그대로' "$root/out" && echo 0 || echo 1)"
run stop > /dev/null 2>&1

# 15. 순서 대기 중 stop하면 남은 로봇은 켜지지 않는다(앞 로봇이 나중에 IDLE이 되어도)
setup; echo STARTING > "$root/state_pode2"
IDLE_TIMEOUT=20 run start t15 > "$root/out15" 2>&1 & sp=$!
sleep 1.5; run stop > /dev/null 2>&1; src=$?
echo IDLE > "$root/state_pode2"; wait $sp; rc=$?
check "순서 대기 중 비상 정지 뒤 남은 로봇은 안 켬(start rc $rc, stop rc $src)" \
  "$([ $rc != 0 ] && [ $src = 0 ] && none_started && ! grep -q 'start pode1' "$root/order" && echo 0 || echo 1)"
run stop > /dev/null 2>&1

# 16b. 한 대씩 켤 때 ros2가 없으면(pc_env.sh를 안 한 터미널) 아무 로봇도 켜지 않고 바로 실패한다
setup; mkdir -p "$root/bin_noros"; ln -sf "$root/bin/ssh" "$root/bin_noros/ssh"
PATH="$root/bin_noros:/usr/bin:/bin" FAKE_ROOT="$root" IDLE_POLL=0.2 IDLE_TIMEOUT=2 bash "$target" start t16b > "$root/out" 2>&1; rc=$?
check "ros2가 없으면 켜기 전에 멈춘다(rc $rc)"   "$([ $rc = 2 ] && none_started && [ ! -e "$root/order" ] && grep -q 'pc_env.sh' "$root/out" && echo 0 || echo 1)"
run stop > /dev/null 2>&1

# 15b. 앞 로봇의 정지 표시를 확인하는 ssh가 실패하면(표시가 있는지 모름) 다음 로봇을 켜지 않는다
setup; touch "$root/ssh_fail_after_start_pode2"
cat > "$root/bin_estopfail_ssh" <<'EOS'
#!/usr/bin/env bash
host=${*: -2:1}; cmd=${*: -1}; h=${host#pinky@}
# pode2(192.168.0.201)가 IDLE이 된 뒤의 정지 표시 확인만 실패시킨다
if [ "$h" = 192.168.0.201 ] && [[ $cmd == *estop.flag* ]] && [[ $cmd != *start.gate* ]] && grep -q 'idle pode2' "$FAKE_ROOT/order" 2>/dev/null; then
  echo "estop_check_failed $h" >> "$FAKE_ROOT/order"; echo "ssh: connect to host $h: Connection timed out" >&2; exit 255; fi
HOME="$FAKE_ROOT/$h" exec bash -c "$cmd"
EOS
mkdir -p "$root/bin15b"; cp "$root/bin_estopfail_ssh" "$root/bin15b/ssh"; ln -sf "$root/bin/ros2" "$root/bin15b/ros2"; chmod +x "$root/bin15b/ssh"
PATH="$root/bin15b:$PATH" FAKE_ROOT="$root" IDLE_POLL=0.2 IDLE_TIMEOUT=5 bash "$target" start t15b > "$root/out" 2>&1; rc=$?
check "정지 표시 확인 ssh가 실패하면 다음 로봇을 안 켬(rc $rc)"   "$([ $rc != 0 ] && [ -e "$k2/logs/started" ] && [ ! -e "$k1/logs/started" ] && ! grep -q 'start pode1' "$root/order"      && grep -q '^idle pode2' "$root/order" && grep -q '^estop_check_failed 192.168.0.201' "$root/order" && echo 0 || echo 1)"
run stop > /dev/null 2>&1

# 15c. 앞 로봇의 logs 폴더를 읽을 수 없으면(정지 표시가 있는지 모름) 다음 로봇을 켜지 않는다
setup; echo STARTING > "$root/state_pode2"
( sleep 1; chmod 000 "$k2/logs"; echo IDLE > "$root/state_pode2" ) > /dev/null 2>&1 &
IDLE_TIMEOUT=8 run start t15c > "$root/out" 2>&1; rc=$?
chmod 755 "$k2/logs"
check "앞 로봇 logs를 읽지 못하면 다음 로봇을 안 켬(rc $rc)"   "$([ $rc != 0 ] && grep -q '^idle pode2' "$root/order" && ! grep -q 'start pode1' "$root/order" && echo 0 || echo 1)"
run stop > /dev/null 2>&1

# 16. PARALLEL=1이면 예전처럼 동시에 켜고 상태를 보지 않는다
setup
PARALLEL=1 run start t16 > "$root/out" 2>&1; rc=$?
check "PARALLEL=1은 세 대를 상태 확인 없이 켠다(rc $rc)" \
  "$([ $rc = 0 ] && [ "$(grep -c '^start ' "$root/order")" = 3 ] && ! grep -q '^idle ' "$root/order" && echo 0 || echo 1)"
run stop > /dev/null 2>&1

# 11~12. md5_check.sh: 커밋과 같으면 통과, 일반 파일을 같은 내용의 바깥 파일 링크로 바꾸면 다름
md5=$here/md5_check.sh
repo=$(git -C "$here" rev-parse --show-toplevel)
rev=$(git -C "$repo" rev-parse HEAD)
h=$root/192.168.0.200
rm -rf "$h/nav2fleet_ws" "$h/nav2fleet_real"; mkdir -p "$h/nav2fleet_ws/src" "$h/nav2fleet_real" "$root/x"
git -C "$repo" archive "$rev" interfaces/fleet_interfaces pode/pode_fsm pode/pode_nav_config pode/pode_avoidance \
  pode/pode_peer_obstacles pode/pode_scan_filter pode/pode_dock pode/pode_plan_keep pode/pode_timing_shim | tar -x -C "$h/nav2fleet_ws/src"
git -C "$repo" archive "$rev" tools/real_pode | tar -x -C "$root/x" && cp -a "$root/x/tools/real_pode/." "$h/nav2fleet_real/"
PATH="$root/bin:$PATH" FAKE_ROOT="$root" bash "$md5" "$rev" pinky@192.168.0.200 > "$root/out" 2>&1; rc=$?
check "md5_check 같음(rc $rc)" "$([ $rc = 0 ] && echo 0 || echo 1)"
f=$h/nav2fleet_ws/src/pode/pode_fsm/package.xml
cp "$f" "$root/x/outside.xml" && rm "$f" && ln -s "$root/x/outside.xml" "$f"
PATH="$root/bin:$PATH" FAKE_ROOT="$root" bash "$md5" "$rev" pinky@192.168.0.200 > "$root/out" 2>&1; rc=$?
check "md5_check가 파일 → 링크 바꿈을 잡는다(rc $rc)" "$([ $rc != 0 ] && echo 0 || echo 1)"

echo "실패 $fails"
exit $((fails > 0))
