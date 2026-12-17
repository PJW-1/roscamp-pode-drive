#!/usr/bin/env bash
# 단계 A: 로봇 한 대를 세워 두고, 1 m 직진과 제자리 한 바퀴씩을 bag으로 남긴다. PC에서 부른다.
#   TAG=1217_a_pode3 run_step_a.sh check | stand | straight [--go] | spin [--go] | stop | fetch | judge
#     check    다른 스택 · 라이다를 쥔 프로세스가 있으면 찍고 멈춘다(바꾸는 것 없음)
#     stand    check → bag 켬 → 스택 띄움 → 60 s 동안 보드 CPU · 온도 · throttled
#     straight · spin   --go가 없으면 검사만 한다. Ctrl+C로 멈춘다
#     stop     움직임 · 스택 · bag을 내린다
#     fetch    bag · CSV · 로그를 PC로 가져오고 md5를 견준다
#     judge    PC에서 표를 낸다
#   환경 값(기본): R(pinky@192.168.0.11) NS(pode3) DIR(ifp_1217, 로봇 집 아래 폴더. 비우면 집 그대로)
#     START("0.70 0.19 0" 놓은 자리 x y 도) DISCOVERY_SERVER(off) IMU(0) SETTLE_S(30) STAND_S(60)
#     SWITCHES(CPU 줄이기 스위치) OUT(이 폴더의 robot/) EXPECT(left,right,straight)
#   DRY=1이면 명령을 찍기만 한다
set -uo pipefail
here=$(dirname "$(readlink -f "$0")")
usage() { sed -n '3,14p' "$0" | cut -c3-; exit 2; }
R=${R:-pinky@192.168.0.11} NS=${NS:-pode3} DIR=${DIR-ifp_1217} START=${START:-0.70 0.19 0}
DS=${DISCOVERY_SERVER:-off} IMU=${IMU:-0} SETTLE_S=${SETTLE_S:-30} STAND_S=${STAND_S:-60}
SWITCHES=${SWITCHES-NO_JSP=1 NO_JOINT_STATES=1 POSE_RELAY=1 WATCHDOG_CPP=1 NAV_LEAN=1}
OUT=${OUT:-$here/robot} EXPECT=${EXPECT-left,right,straight} DRY=${DRY:-0} TAG=${TAG:-}
[ $# -ge 1 ] && [ $# -le 2 ] || usage
step=$1 go=${2:-}
[ -z "$go" ] || { [ "$go" = --go ] && [[ $step =~ ^(straight|spin)$ ]]; } || usage
[[ $NS =~ ^[a-z_][a-z0-9_]*$ ]] || { echo "NS가 틀림: $NS"; exit 2; }
[[ $DIR =~ ^[A-Za-z0-9_./-]*$ ]] || { echo "DIR이 틀림: $DIR"; exit 2; }
[[ $DS =~ ^[A-Za-z0-9.:-]+$ ]] || { echo "DISCOVERY_SERVER가 틀림: $DS"; exit 2; }
[[ $IMU =~ ^[01]$ && $SETTLE_S =~ ^[0-9]+$ && $STAND_S =~ ^[1-9][0-9]*$ ]] || { echo "IMU · SETTLE_S · STAND_S가 틀림"; exit 2; }
[[ $SWITCHES =~ ^([A-Z_]+=[A-Za-z0-9_.]*( |$))*$ ]] || { echo "SWITCHES가 틀림: $SWITCHES"; exit 2; }
num='-?[0-9]+(\.[0-9]+)?'
[[ $START =~ ^$num\ $num\ $num$ ]] || { echo "START가 틀림: \"x y 도\""; exit 2; }
read -r X Y DEG <<< "$START"
YAW=$(awk -v d="$DEG" 'BEGIN { printf "%.4f", d * atan2(0, -1) / 180 }')
[ "$step" = check ] || [[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "TAG를 준다(예: TAG=1217_a_pode3)"; exit 2; }

SSH=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=2 -o ServerAliveCountMax=3)
run() {  # 명령 하나. DRY=1이면 찍기만
  if [ "$DRY" = 1 ]; then printf 'DRY:'; printf ' %q' "$@"; echo; else "$@"; fi
}
base=${DIR:+$DIR/}
# 로봇 쪽 앞머리: 키트가 읽는 HOME을 바꾸고 키트 폴더로 간다
pre="${DIR:+export HOME=\$HOME/$DIR; }cd \$HOME/nav2fleet_real || exit 1; "
rs() { run ssh "${SSH[@]}" "$R" "$pre$1"; }
ros="export DISCOVERY_SERVER=$DS; SUPER=1 source ./env.sh || exit 1; "

check() {
  echo "== 검사 $NS ($R, 폴더 ~/${DIR})"
  rs '
bad=0
on=$(ps -eo pid=,user=,lstart=,args= | grep -E "[r]eal_pode\.launch|[s]llidar_node|[p]inky_bringup" | cut -c1-200)
[ -z "$on" ] || { echo "$on"; echo "멈춤: 다른 스택이 돌고 있다(위 목록)"; bad=1; }
for p in /proc/[0-9]*; do
  ls -l "$p/fd" 2> /dev/null | grep -q -- "-> /dev/ttyS0$" || continue
  echo "멈춤: 라이다 장치 /dev/ttyS0을 연 프로세스 ${p#/proc/}: $(tr "\0" " " < "$p/cmdline" | cut -c1-150)"; bad=1
done
echo "키트 커밋: $(cat SOURCE_COMMIT 2> /dev/null || cat ../SOURCE_COMMIT 2> /dev/null || echo 적혀 있지 않음)"
f=/boot/firmware/config.txt
if [ -r $f ]; then i2c=$(grep -E "^[^#]*i2c_vc_baudrate" $f || echo "i2c_vc_baudrate 설정 없음"); else i2c="재지 못함($f를 읽지 못함)"; fi
echo "IMU I2C 속도: $i2c"
echo "온도 · throttled: $(vcgencmd measure_temp 2>&1) $(vcgencmd get_throttled 2>&1)"
echo "디스크 남음: $(df -h --output=avail . | tail -1)"
exit $bad'
}

stop_all() {
  local rc=0
  echo "== 내림"
  # 움직임이 속도 0을 보내고 끝나게 먼저 TERM을 보낸다
  rs 'p=$(cat $HOME/step_a/move.pid 2> /dev/null)
if [ -n "$p" ] && tr "\0" " " 2> /dev/null < /proc/$p/cmdline | grep -q "step_a/move.py"; then
  kill -TERM "$p"; sleep 1; echo "움직임에 TERM($p)"
fi; ./stop.sh' || rc=1
  rs './bag_record.sh stop' || rc=1
  return $rc
}

case $step in
  check) check ;;
  stand)
    check || exit 1
    if [ "$IMU" = 1 ]; then
      rs 'grep -q IMU_REC start.sh || { echo "멈춤: 이 키트의 start.sh는 IMU_REC를 모른다. IMU=0으로 한다"; exit 1; }' || exit 1
    fi
    rs "[ ! -e bags/$TAG ] || { echo '멈춤: bags/$TAG가 이미 있다. 다른 TAG를 준다'; exit 1; }; mkdir -p \$HOME/step_a" || exit 1
    run scp -q "${SSH[@]}" "$here/move.py" "$R:${base}step_a/move.py" || exit 1
    fail() { trap - INT TERM; echo "stand 실패: $1"; stop_all; exit 1; }
    trap 'fail "멈추라는 신호"' INT TERM
    rs "DISCOVERY_SERVER=$DS BAG_LEAN=1 BAG_IMU=$IMU ./bag_record.sh start $NS $TAG" || fail "bag"
    rs "env DISCOVERY_SERVER=$DS IMU_REC=$IMU $SWITCHES ./start.sh $NS $X $Y $YAW" || fail "start.sh"
    rs "${ros}python3 \$HOME/step_a/move.py --ns $NS wait" || fail "토픽"
    echo "== ${SETTLE_S} s 쉬고 ${STAND_S} s 동안 잰다"
    run sleep "$SETTLE_S" || fail "쉬기"
    rs "python3 cpu_log.py --out logs/cpu_$TAG.csv --duration $STAND_S --match component_container --match pode_fsm --match sllidar_node --match bringup; tail -1 logs/cpu_$TAG.csv" || fail "cpu_log"
    trap - INT TERM
    echo "== 서 있기 끝. 스택과 bag은 켜 둔 채다" ;;
  straight|spin)
    tty=; [ -n "$go" ] && tty=-tt
    run mkdir -p "$OUT/$TAG"
    # 우리 스택과 이 TAG의 bag이 살아 있을 때만 움직인다
    run ssh $tty "${SSH[@]}" "$R" "${pre}pgrep -g \"\$(cat logs/launch.pid)\" > /dev/null || { echo '멈춤: 우리 스택이 안 돈다. stand부터'; exit 1; }
read -r p n < logs/bag.pid && [ \"\$n\" = $TAG ] && kill -0 \"\$p\" || { echo '멈춤: bag $TAG 녹화가 안 돈다'; exit 1; }
${ros}echo \$\$ > \$HOME/step_a/move.pid; exec python3 \$HOME/step_a/move.py --ns $NS $go $step" \
      | if [ "$DRY" = 1 ]; then cat; else tee -a "$OUT/$TAG/move.log"; fi
    rc=${PIPESTATUS[0]}
    [ "$rc" = 0 ] || echo "$step이 끝까지 가지 못함($rc). 스택은 켜 둔 채다. 내리려면 stop"
    exit "$rc" ;;
  stop) stop_all ;;
  fetch)
    to=$OUT/$TAG
    [ ! -e "$to/bag" ] || { echo "멈춤: $to/bag이 이미 있다"; exit 1; }
    run mkdir -p "$to"
    run scp -rq "${SSH[@]}" "$R:${base}nav2fleet_real/bags/$TAG" "$to/bag" || { echo "bag을 못 가져옴"; exit 1; }
    run scp -q "${SSH[@]}" "$R:${base}nav2fleet_real/logs/cpu_$TAG.csv" "$R:${base}nav2fleet_real/logs/bag_$TAG.log" "$to/" || { echo "CSV · bag 로그를 못 가져옴"; exit 1; }
    rs 'cat "$(ls -t logs/launch_*.log | head -1)"' > "$([ "$DRY" = 1 ] && echo /dev/stdout || echo "$to/launch.log")"
    [ "$DRY" = 1 ] && { echo "DRY: md5 견주기 · zstd"; exit 0; }
    a=$(rs "cd bags/$TAG && md5sum *.mcap") b=$(cd "$to/bag" && md5sum ./*.mcap | sed 's# \./# #')
    [ -n "$a" ] && [ "$a" = "$b" ] || { echo "멈춤: 로봇과 PC의 bag md5가 다르다"; exit 1; }
    zstd -q "$to"/bag/*.mcap || exit 1
    echo "가져옴: $to (md5 같음, 올릴 것은 bag/*.mcap.zst)" ;;
  judge)
    to=$OUT/$TAG
    set +u; source /opt/ros/jazzy/setup.bash; set -u
    cmd=(python3 "$here/judge_step_a.py" "$to/bag" "$NS" "--start=$X,$Y,$DEG" --expect "$EXPECT" --cpu "$to/cpu_$TAG.csv")
    [ "$DRY" = 1 ] && { run "${cmd[@]}"; exit 0; }
    "${cmd[@]}" | tee "$to/judge.md"
    exit "${PIPESTATUS[0]}" ;;
  *) usage ;;
esac
