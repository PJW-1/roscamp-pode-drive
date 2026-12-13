#!/usr/bin/env bash
# Smac 2D · NavFn 보기 판(사용자 12-13 15:55 지시 A2). 판정하는 판이 아니고 Gazebo 화면 + rviz로 보기만 한다.
#   bash watch_planner.sh smac2d|navfn   # 칸 1을 watch_tb.sh hold로 쥔 채로 e3q2_cart_aisle 구간을 REPEATS번(기본 1) 돈다
# 어제 판(exp/a3g-smac2d-gz-2026-12-12)과 같다: 장면 e3q2_cart_aisle.yaml, A3g, 덮어쓰기 a3g_<planner>.yaml,
# nav_map_variant:=a1, 명령 응답 모형(v2_chain.sh RESP) · 각가속도 20 · odom 30 Hz. 다른 것은 화면을 켜는 것과
# AMCL을 실물 값으로 덮는 것(make_planner_override.py), 칸 1을 watch_tb.sh의 holder로 쥐는 것뿐이다.
# 판 중 /pode1/amcl 값을 읽어 <칸>/amcl_params.txt에 남기고, 실물 값이 아니면 칸을 실패로 끝낸다.
# 구간마다 watch_line.py · watch_detail.py가 한 줄씩 찍는다(<칸>/lines.txt).
# WHEEL_SHAPE(sphere): Gazebo 바퀴 충돌 모양(gz.launch.py wheel_shape). sphere는 제조사 모델(반지름 0.028 m 구, 폭 0.153 m),
#   disc는 바퀴 축 자리의 얇은 원판(폭 0.098 m, 사용자 12-13 16:1x "원판 바퀴로 다시"). 판 중 robot_description을 읽어
#   <칸>/robot_description.txt에 남기고, 바퀴 모양이 다르면 칸을 실패로 끝낸다.
set -u
main() {
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=$(cd "$HERE/.." && pwd)
REPO=$(cd "$W/../../.." && pwd)
BUILD=${PLANNER_BUILD:-$HOME/gg_build/tbshape}
WATCH_ROOT=${WATCH_ROOT:-$HOME/gz_runs/turn_band_watch_2026-12-13}
WATCH_DOMAIN=${WATCH_DOMAIN:-92}
REPEATS=${REPEATS:-1}
WHEEL_SHAPE=${WHEEL_SHAPE:-sphere}
SLOT1=$HOME/ros2camp/.heavy_run.lock
HOLD_PID=$WATCH_ROOT/hold.pid
SCENE=$HERE/e3q2_cart_aisle.yaml; SCEN=e3q2_cart_aisle
CTL=FollowPathMPPI_G_settle_A3_e_f_g
RESP=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072  # v2_chain.sh와 같다
case "${1:-}" in smac2d|navfn) ;; *) sed -n '2,8p' "$0"; return 2 ;; esac
case $WHEEL_SHAPE in sphere|disc) ;; *) echo "WHEEL_SHAPE must be sphere or disc, got '$WHEEL_SHAPE'" >&2; return 2 ;; esac
mkdir -p "$WATCH_ROOT"
say() { echo "$(date '+%F %T') $*" | tee -a "$WATCH_ROOT/watch.log"; }
RUN_LOCK=$WATCH_ROOT/run.lock  # watch_tb.sh와 같은 잠금: 판이 도는 동안 release가 거절된다
holder() {  # watch_tb.sh holder()와 같다
  local p fd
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
exec {rl}>>"$RUN_LOCK"
flock -n "$rl" || { say "another watch run is going: one at a time"; return 1; }
held || { say "slot 1 is not held by this watcher: run 'watch_tb.sh hold' first"; return 1; }
set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$BUILD/install/local_setup.bash"; set -u
export ROS_DOMAIN_ID=$WATCH_DOMAIN
bash "$REPO/results/2026-12-11/mppi_a3h/scripts/precheck_home.sh" "$WATCH_DOMAIN" > /dev/null 2>&1 \
  || { say "precheck failed on domain $WATCH_DOMAIN (real topics?): stop"; return 1; }
cell=watch_a3g_${1}_aisle_amclreal_wheel${WHEEL_SHAPE}_$(date +%m%d_%H%M%S)
RUN=$WATCH_ROOT/$cell
mkdir -p "$RUN"
python3 "$REPO/results/2026-12-11/mppi_a3h/scripts/check_setup.py" --install "$BUILD/install" > "$RUN/check_setup.txt" 2>&1 \
  || { cat "$RUN/check_setup.txt"; say "check_setup failed: stop"; return 1; }
python3 "$W/make_watch_override.py" --amcl-base-errors \
  "$BUILD/install/pode_nav_config/share/pode_nav_config/params/nav2_params.yaml" > "$RUN/amcl_base.txt" 2>&1 \
  || { cat "$RUN/amcl_base.txt"; say "installed amcl block differs from the repo: stop"; return 1; }
python3 "$HERE/make_planner_override.py" "$HERE/a3g_$1.yaml" "$RUN/watch_override.yaml" > "$RUN/override.txt" 2>&1 \
  || { cat "$RUN/override.txt"; say "override check failed: stop"; return 1; }
say "$cell: planner $1 scene $SCEN controller $CTL repeats $REPEATS domain $WATCH_DOMAIN (AMCL real, wheel $WHEEL_SHAPE)"
python3 "$W/watch_line.py" --legs "$RUN/legs" --scene "$SCENE" --follow --until "$RUN/END" --parent $$ \
  --out "$RUN/lines.txt" {rl}>&- &
lp=$!
amcl_read() {  # watch_tb.sh와 같다
  local k v i line
  while :; do
    line=
    for k in z_hit z_rand max_beams laser_max_range update_min_d update_min_a; do
      for i in 1 2 3; do
        v=$(timeout 20 ros2 param get --no-daemon --spin-time 3 /pode1/amcl "$k" 2>&1 | tail -1)
        case "$v" in *"value is: "*) break ;; esac
      done
      case "$v" in *"value is: "*) line="$line $k=${v##*value is: }" ;; *) line=; break ;; esac
    done
    [ -n "$line" ] && echo "set $(date '+%T')$line"
    sleep 10
  done
}
amcl_read > "$RUN/amcl_params.txt" 2>&1 {rl}>&- &
ap=$!
desc_read() {  # 판 중 robot_description 한 번(띄우는 데 시간이 걸리므로 5 s마다 다시 시도)
  local v
  while :; do
    v=$(timeout 20 ros2 param get --no-daemon --spin-time 3 /pode1/robot_state_publisher robot_description 2>&1)
    case "$v" in *"<robot"*) echo "$v"; return 0 ;; esac
    sleep 5
  done
}
desc_read > "$RUN/robot_description.txt" 2>&1 {rl}>&- &
dp=$!
ODOM_HZ=30 ANGULAR_ACCEL=20 TUNE_LOCK= TUNE_OUT_ROOT=$WATCH_ROOT \
  BENCH_BAG_REGEX='^/pode1/(plan|plan_kept|amcl_pose|sim/truth|cmd_vel|tf|tf_static)$' \
  TUNE_LAUNCH_EXTRA="nav_map_variant:=a1 gui:=true rviz:=true wheel_shape:=$WHEEL_SHAPE" \
  bash "$REPO/tools/nav_bench/tune_cell.sh" "$cell" "$WATCH_DOMAIN" "$SCENE" "$SCEN" "$CTL" "$REPEATS" "$RESP" \
  "$RUN/watch_override.yaml" > "$RUN/cell.out" 2>&1
rc=$?
touch "$RUN/END"; wait $lp
kill $ap 2>/dev/null; wait $ap 2>/dev/null
kill $dp 2>/dev/null; wait $dp 2>/dev/null
# 바퀴 모양 확인: sphere면 반지름 0.028 구가 둘, disc면 길이 0.0015 원통이 둘이고 구는 없다
nsph=$(grep -o 'sphere radius="0.028"' "$RUN/robot_description.txt" 2>/dev/null | wc -l)
ndisc=$(grep -o 'length="0.0015"' "$RUN/robot_description.txt" 2>/dev/null | wc -l)
case $WHEEL_SHAPE in
  sphere) [ "$nsph" -ge 2 ] && [ "$ndisc" = 0 ] ;;
  disc) [ "$nsph" = 0 ] && [ "$ndisc" -ge 2 ] ;;
esac && say "wheel check: OK $WHEEL_SHAPE (sphere 0.028 x$nsph, disc 0.0015 x$ndisc)" \
  || { say "wheel check failed: want $WHEEL_SHAPE, robot_description has sphere 0.028 x$nsph, disc 0.0015 x$ndisc"; rc=1; }
mapfile -t logs < <(ls -v "$RUN/$SCEN"/launch_*.out 2>/dev/null)
after=; if [ ${#logs[@]} -gt 1 ]; then prev=${logs[${#logs[@]}-2]}; after=$(date -r "$prev" +%T); fi
if python3 "$W/make_watch_override.py" --amcl-check "$RUN/amcl_params.txt" real ${after:+--after "$after"} \
  > "$RUN/amcl_check.txt" 2>&1; then
  say "$(cat "$RUN/amcl_check.txt") (AMCL real)"
else
  say "amcl param check failed: $(tail -1 "$RUN/amcl_check.txt")"; rc=1
fi
lo=$(ls -v "$RUN/$SCEN"/launch_*.out 2>/dev/null | tail -1)
pl=$(grep -m1 -o 'Created global planner plugin [^ ]* of type [^ ]*' "$lo" 2>/dev/null)
say "planner: ${pl:-no planner line} (${lo##*/})"
if [ -d "$RUN/$SCEN/bag" ]; then
  python3 "$W/watch_detail.py" --legs "$RUN/legs" --bag "$RUN/$SCEN/bag" --scene "$SCENE" \
    --override "$RUN/watch_override.yaml" --out "$RUN/lines.txt" 2> "$RUN/detail.err" || say "watch_detail failed, see $RUN/detail.err"
else
  say "no bag in $RUN/$SCEN: detail lines skipped"
fi
say "$cell end rc=$rc (see $RUN)"
return $rc
}
main "$@"; exit $?
