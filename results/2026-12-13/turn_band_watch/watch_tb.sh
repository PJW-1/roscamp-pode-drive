#!/usr/bin/env bash
# 감속 회전 구간(TurnBandShim) 보기 판(사용자 12-13 14:00 지시 2 · 3). 판정하는 판이 아니고 Gazebo 화면으로 보기만 한다.
#   bash watch_tb.sh hold       # 칸 1(~/ros2camp/.heavy_run.lock)을 잡아 쥐고 있는다. 남이 쥐고 있으면 기다린다(뒤에서 부른다)
#   bash watch_tb.sh tb         # 칸 1을 쥔 채로 Gazebo 화면 + rviz를 띄워 구간을 REPEATS번 돈다(TB)
#   bash watch_tb.sh a3g        # 같은 장면을 A3g로(비교용)
#   bash watch_tb.sh release    # 쥔 칸 1을 놓는다(사용자가 "끝"이라고 할 때)
# 숫자는 환경 값으로 바꾼다(괄호는 어제 판 값): TB_MIN_DEG(29) TB_MAX_DEG(75, 바깥 RotationShim 문턱도 같이)
#   TB_V_MAX(0.12) TB_V_MIN(0.03) TB_W(1.0) TB_CHECK_S(1.0). 예: TB_V_MIN=0.05 TB_MAX_DEG=60 bash watch_tb.sh tb
# 그 밖: REPEATS(2, 사용자 "두 판 정도") WATCH_DOMAIN(92) WATCH_ROOT(~/gz_runs/turn_band_watch_2026-12-13)
#   TB_BUILD(~/gg_build/turnband: 어제 판 설치본, 플러그인 코드는 이 브랜치와 같음)
# 조건은 어제 판(results/2026-12-12/turn_band)과 같다: 장면 tb_drop.yaml(로봇 x 0.62를 넘으면 카트가 통로로 들어옴),
# 출발 O_IN → goal M_E, nav_map_variant:=a1, 명령 응답 모형(v2_chain.sh RESP) · 각가속도 20 · odom 30 Hz, lidar 잡음 0.003.
# 다른 것은 gui:=true rviz:=true와 bag을 남기지 않는 것뿐이다. 구간 사이에는 bench_node가 RPP로 출발점에 돌아간다(재지 않음).
# 구간이 끝날 때마다 한 줄(watch_line.py)을 찍고 <칸>/lines.txt에 남긴다. 숫자를 바꾸려면 끝난 뒤 새 값으로 다시 부른다.
set -u
main() {
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
TB_BUILD=${TB_BUILD:-$HOME/gg_build/turnband}
WATCH_ROOT=${WATCH_ROOT:-$HOME/gz_runs/turn_band_watch_2026-12-13}
WATCH_DOMAIN=${WATCH_DOMAIN:-92}
REPEATS=${REPEATS:-2}
SLOT1=$HOME/ros2camp/.heavy_run.lock
HOLD_PID=$WATCH_ROOT/hold.pid
SCENE=$REPO/results/2026-12-12/turn_band/scenes/tb_drop.yaml
A3G=FollowPathMPPI_G_settle_A3_e_f_g
TB=${A3G}_tb
RESP=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072  # v2_chain.sh와 같다
mkdir -p "$WATCH_ROOT"
say() { echo "$(date '+%F %T') $*" | tee -a "$WATCH_ROOT/watch.log"; }
# run.lock: 판(tb · a3g)과 release를 한 줄로 세운다. 판은 이 잠금을 쥔 채로 칸 1을 확인하고 끝까지 돌며,
# tune_cell.sh 아래 자식(Gazebo · Nav2)도 이 fd를 물려받으므로 부모가 먼저 죽어도 자식이 사는 동안 release는 거절된다.
RUN_LOCK=$WATCH_ROOT/run.lock
holder() {  # 쥐는 프로세스: pid 파일의 프로세스가 watch_tb_hold이고, 칸 1 파일을 연 fd가 그 잠금을 쥐고 있다
  local p fd    # (fdinfo의 lock: 줄은 그 fd가 잠금의 주인일 때만 나온다: 파일을 열기만 한 프로세스는 아님)
  p=$(cat "$HOLD_PID" 2>/dev/null) || return 1
  [ -n "$p" ] && kill -0 "$p" 2>/dev/null || return 1
  [ "$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null)" = "watch_tb_hold infinity " ] || return 1
  for fd in /proc/$p/fd/*; do
    [ "$(readlink -f "$fd" 2>/dev/null)" = "$(readlink -f "$SLOT1")" ] || continue
    grep -q "^lock:.*WRITE" "/proc/$p/fdinfo/${fd##*/}" 2>/dev/null && { echo "$p"; return 0; }
  done
  return 1
}
held() { holder > /dev/null && ! flock -n "$SLOT1" true; }
case "${1:-}" in
  hold)
    held && { say "slot 1 already held by this watcher (pid $(cat "$HOLD_PID"))"; exit 0; }
    say "waiting for slot 1 to hold it"
    HEAVY_SLOT_ONLY=1 bash "$HOME/ros2camp/heavy_slot.sh" bash -c \
      'echo $$ > "$0"; exec -a watch_tb_hold sleep infinity' "$HOLD_PID" 2>> "$WATCH_ROOT/watch.log"
    ;;
  release)
    exec {rl}>>"$RUN_LOCK"
    flock -n "$rl" || { say "a watch run is going: release after it ends"; exit 1; }
    if p=$(holder); then
      kill "$p"; rm -f "$HOLD_PID"; say "slot 1 released"
    else
      say "no holder to release"
    fi
    ;;
  tb|a3g)
    case $1 in tb) CTL=$TB ;; a3g) CTL=$A3G ;; esac
    exec {rl}>>"$RUN_LOCK"
    flock -n "$rl" || { say "another watch run is going: one at a time"; exit 1; }
    held || { say "slot 1 is not held by this watcher: run 'watch_tb.sh hold' first"; exit 1; }
    set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$TB_BUILD/install/local_setup.bash"; set -u
    export ROS_DOMAIN_ID=$WATCH_DOMAIN
    # 남의 gz sim이 돌면 tune_cell.sh가 끝날 때까지 기다린다(cell.out에 적음)
    bash "$REPO/results/2026-12-11/mppi_a3h/scripts/precheck_home.sh" "$WATCH_DOMAIN" > /dev/null 2>&1 \
      || { say "precheck failed on domain $WATCH_DOMAIN (real topics?): stop"; exit 1; }
    cell=watch_${1}_$(date +%m%d_%H%M%S)
    RUN=$WATCH_ROOT/$cell
    mkdir -p "$RUN"
    python3 "$REPO/results/2026-12-11/mppi_a3h/scripts/check_setup.py" --install "$TB_BUILD/install" > "$RUN/check_setup.txt" 2>&1 \
      || { cat "$RUN/check_setup.txt"; say "check_setup failed: stop"; exit 1; }
    python3 "$REPO/results/2026-12-12/turn_band/scripts/tb_check.py" --install "$TB_BUILD/install" > "$RUN/tb_check.txt" 2>&1 \
      || { cat "$RUN/tb_check.txt"; say "tb_check failed: stop"; exit 1; }
    python3 "$HERE/make_watch_override.py" --out "$RUN/watch_override.yaml" | tee "$RUN/override.txt"
    [ "${PIPESTATUS[0]}" = 0 ] || { say "override check failed: stop"; exit 1; }
    say "$cell: $(tail -1 "$RUN/override.txt" | sed 's/.*yaml //') controller $CTL repeats $REPEATS domain $WATCH_DOMAIN"
    python3 "$HERE/watch_line.py" --legs "$RUN/legs" --scene "$SCENE" --follow --until "$RUN/END" --parent $$ \
      --out "$RUN/lines.txt" {rl}>&- &
    lp=$!
    ODOM_HZ=30 ANGULAR_ACCEL=20 BENCH_BAG_REGEX= TUNE_LOCK= TUNE_OUT_ROOT=$WATCH_ROOT \
      TUNE_LAUNCH_EXTRA="nav_map_variant:=a1 gui:=true rviz:=true" \
      bash "$REPO/tools/nav_bench/tune_cell.sh" "$cell" "$WATCH_DOMAIN" "$SCENE" tb_drop "$CTL" "$REPEATS" "$RESP" \
      "$RUN/watch_override.yaml" > "$RUN/cell.out" 2>&1
    rc=$?
    touch "$RUN/END"; wait $lp
    say "$cell end rc=$rc ($(wc -l < "$RUN/lines.txt" 2>/dev/null || echo 0) legs, see $RUN)"
    return $rc
    ;;
  *) sed -n '2,15p' "$0"; return 2 ;;
esac
}
# 함수 전체를 먼저 읽으므로 도는 중에 이 파일을 고쳐도 안전하다
main "$@"
exit $?
