#!/usr/bin/env bash
# robots.sh 시험: 가짜 ssh가 로봇마다 임시 HOME에서 원격 명령을 돌린다(로봇 · 네트워크 안 씀)
#   test_robots.sh [검사할 robots.sh]
set -uo pipefail
here=$(dirname "$(readlink -f "$0")")
target=$(readlink -f "${1:-$here/robots.sh}")
root=$(mktemp -d)
trap 'for f in "$root"/*/nav2fleet_real/logs/cpu.pid "$root"/*/stub.pid; do [ -f "$f" ] && kill -KILL "$(cat "$f")" 2>/dev/null; done; rm -rf -- "$root"' EXIT
mkdir -p "$root/bin"
cat > "$root/bin/ssh" <<'EOF'
#!/usr/bin/env bash
host=${*: -2:1}; cmd=${*: -1}; h=${host#pinky@}
[ "$h" = "${FAKE_DOWN:-}" ] && { echo "ssh: connect to host $h: No route to host" >&2; exit 255; }
HOME="$FAKE_ROOT/$h" exec bash -c "$cmd"
EOF
chmod +x "$root/bin/ssh"
setup() {  # 로봇 셋의 가짜 실행 묶음을 새로 만든다
  local h k
  for h in 192.168.0.200 192.168.0.201 192.168.0.202; do
    k="$root/$h/nav2fleet_real"
    rm -rf "${k:?}"; mkdir -p "$k/logs"
    printf '#!/usr/bin/env bash\ncd "$(dirname "$0")"; [ -e fail_stop ] && exit 1; rm -f logs/started; echo stopped\n' > "$k/stop.sh"
    printf '#!/usr/bin/env bash\ncd "$(dirname "$0")"; [ -e fail_start ] && exit 1; touch logs/started; echo started\n' > "$k/start.sh"
    printf '#!/usr/bin/env bash\n[ "$1" = start ] && sleep "${FAKE_BAG_DELAY:-0}"; exit 0\n' > "$k/bag_record.sh"
    # 실물에서 본 것처럼 SIGINT를 무시하는 로거
    printf 'import signal, time\nsignal.signal(signal.SIGINT, signal.SIG_IGN)\nwhile True:\n    time.sleep(0.2)\n' > "$k/cpu_log.py"
    chmod +x "$k"/*.sh
  done
}
run() { PATH="$root/bin:$PATH" FAKE_ROOT="$root" bash "$target" "$@"; }
fails=0
check() {  # 이름 조건(0이면 통과)
  if [ "$2" = 0 ]; then echo "통과: $1"; else echo "실패: $1"; fails=$((fails + 1)); fi
}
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

# 4. bag 준비를 기다리는 동안 stop하면 그 뒤 출발하지 않는다
setup
FAKE_BAG_DELAY=2 run start t4 > "$root/out4" 2>&1 & sp=$!
sleep 0.7; run stop > /dev/null 2>&1; wait $sp; rc=$?
check "시작 중 비상 정지 뒤 출발 안 함(rc $rc)" "$([ ! -e "$k1/logs/started" ] && [ ! -e "$k2/logs/started" ] && echo 0 || echo 1)"
run stop > /dev/null 2>&1

# 5. SIGINT를 무시하는 cpu_log도 stop이 멈춘다
setup
run start t5 > /dev/null 2>&1
p=$(cat "$k1/logs/cpu.pid" 2>/dev/null); echo "${p:-0}" > "$root/192.168.0.200/stub.pid"
run stop > "$root/out" 2>&1; rc=$?
sleep 0.3
check "cpu_log를 멈춘다(pid ${p:-없음}, rc $rc)" "$([ -n "$p" ] && ! kill -0 "$p" 2>/dev/null && [ $rc = 0 ] && echo 0 || echo 1)"

# 6. cpu.pid가 남의 프로세스를 가리키면 신호를 보내지 않는다
setup
# 백그라운드에서도 SIGINT · SIGTERM에 죽도록 기본 처리로 되돌린 남의 프로세스
python3 -c 'import signal, time; signal.signal(signal.SIGINT, signal.SIG_DFL); time.sleep(30)' & other=$!
sleep 0.3; echo $other > "$root/192.168.0.200/stub.pid"; echo $other > "$k1/logs/cpu.pid"
run stop > /dev/null 2>&1
check "남의 PID에 신호 안 보냄" "$(kill -0 $other 2>/dev/null && echo 0 || echo 1)"
kill $other 2>/dev/null

# 7. 우리 녹화기가 없으면 status가 '없음'이라 한다(자기 명령줄이나 PC의 다른 녹화기에 걸리지 않음)
setup
run status > "$root/out" 2>&1
check "status bag 판정이 남의 명령줄에 걸리지 않음" "$(grep -q 'bag 돎' "$root/out" && echo 1 || echo 0)"

# 8. 우리 녹화기(작업 폴더 · bag 인자가 맞음)가 돌면 '돎'이라 한다
setup
(cd "$k1" && exec -a recorder python3 -c 'import time; time.sleep(30)' -o bags/t8) & rec=$!
echo $rec > "$root/192.168.0.201/stub.pid"; echo "$rec t8" > "$k1/logs/bag.pid"; sleep 0.3
run status > "$root/out" 2>&1
check "status가 우리 녹화기를 찾는다" "$(grep -q '\[pode1\].*bag 돎' "$root/out" && echo 0 || echo 1)"
kill $rec 2>/dev/null

echo "실패 $fails"
exit $((fails > 0))
