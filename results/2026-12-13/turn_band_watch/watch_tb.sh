#!/usr/bin/env bash
# 감속 회전 구간(TurnBandShim) 보기 판(사용자 12-13 14:00 지시 2 · 3). 판정하는 판이 아니고 Gazebo 화면으로 보기만 한다.
#   bash watch_tb.sh hold       # 칸 1(~/ros2camp/.heavy_run.lock)을 잡아 쥐고 있는다. 남이 쥐고 있으면 기다린다(뒤에서 부른다)
#   bash watch_tb.sh tb         # 칸 1을 쥔 채로 Gazebo 화면 + rviz를 띄워 구간을 REPEATS번 돈다(TB)
#   bash watch_tb.sh a3g        # 같은 장면을 A3g로(비교용)
#   bash watch_tb.sh release    # 쥔 칸 1을 놓는다(사용자가 "끝"이라고 할 때)
# 숫자는 환경 값으로 바꾼다(괄호는 어제 판 값): TB_MIN_DEG(29) TB_MAX_DEG(75, 바깥 RotationShim 문턱도 같이)
#   TB_V_MAX(0.12) TB_V_MIN(0.03) TB_W(1.0) TB_CHECK_S(1.0). 예: TB_V_MIN=0.05 TB_MAX_DEG=60 bash watch_tb.sh tb
#   TB_SHAPE(1, 사용자 12-13 14:45): 구간 속도 곡선 지수 p, 1 ~ 5. v = v_min + (v_max - v_min)(1 - t)^p, 1이면 어제 직선
#   TB_KNEE_DEG(0 = 끔) · TB_KNEE_V(사용자 12-13 15:20): 꺾인 직선. min → knee에서 v_max → knee_v, knee → max에서 knee_v → v_min.
#     켜면 min < knee < max, v_min <= knee_v <= v_max, TB_SHAPE 1만
# 장면: TB_SCENE=pre(기본, 사용자 12-13 14:2x: 카트를 처음부터 (0.90, 0.645)에 놓아 둠, scenes/tb_pre.yaml)
#   또는 TB_SCENE=drop(어제 판 장면: 로봇 x 0.62를 넘으면 카트가 통로로 미끄러져 들어옴)
# AMCL: TB_AMCL=real(기본, 사용자 12-13 15:20) 또는 sim(launch_parts.SIM_AMCL이 실물 값을 덮은 그대로). real은 SIM_AMCL이 덮는 여섯 키를
#   실물 nav2_params.yaml 값으로 다시 덮음, 덮어쓰기 파일의 amcl 블록). 어느 쪽이든 판이 도는 중에 /pode1/amcl 값을 읽어
#   <칸>/amcl_params.txt에 남기고, 기대 값과 다르면 칸을 실패로 끝낸다(amcl param check failed)
# 짧은 기록: /pode1/plan · plan_kept · amcl_pose · sim/truth · cmd_vel · tf를 <칸>/<장면>/bag에 남기고, controller 로그는
#   <칸>/<장면>/launch_<시도>.out에 남는다. 칸이 끝나면 watch_detail.py가 구간마다 한 줄을 더 찍는다(멈춤의 시각 · 각 · 낸 쪽,
#   길 뒤집힘 수, AMCL 방향 오차 최대).
# 바퀴: WHEEL_SHAPE=sphere(기본, 제조사 구 바퀴 폭 0.153 m) 또는 disc(얇은 원판 폭 0.098 m, one_pode.launch.py wheel_shape).
#   판 중 robot_description을 읽어 <칸>/robot_description.txt에 남기고, 바퀴 모양이 다르면 칸을 실패로 끝낸다(wheel check failed)
# 몸 여유: WATCH_LOCAL_PAD=<m>(비면 덮지 않음 = nav2_params.yaml 0.0, B2 사용자 12-13 15:55). 덮어쓰기에 local costmap
#   footprint_padding을 넣고, 판 중 /pode1/local_costmap/local_costmap 값을 읽어 <칸>/pad_params.txt에 남겨 다르면 실패
# 그 밖: REPEATS(2, 사용자 "두 판 정도") WATCH_DOMAIN(92) WATCH_ROOT(~/gz_runs/turn_band_watch_2026-12-13)
#   TB_BUILD(~/gg_build/tbshape: build_tbshape.sh가 어제 판 설치본 ~/gg_build/turnband를 복사하고 곡선 지수가 든
#   pode_turn_band만 다시 빌드한 것. p 1이면 출력이 어제 플러그인과 같다. 어제 설치본으로 돌리려면 TB_BUILD=~/gg_build/turnband)
# 조건은 어제 판(results/2026-12-12/turn_band)과 같다: 장면 tb_drop.yaml(로봇 x 0.62를 넘으면 카트가 통로로 들어옴),
# 출발 O_IN → goal M_E, nav_map_variant:=a1, 명령 응답 모형(v2_chain.sh RESP) · 각가속도 20 · odom 30 Hz, lidar 잡음 0.003.
# 다른 것은 gui:=true rviz:=true와 bag을 남기지 않는 것뿐이다. 구간 사이에는 bench_node가 RPP로 출발점에 돌아간다(재지 않음).
# 구간이 끝날 때마다 한 줄(watch_line.py)을 찍고 <칸>/lines.txt에 남긴다. 숫자를 바꾸려면 끝난 뒤 새 값으로 다시 부른다.
set -u
main() {
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
TB_BUILD=${TB_BUILD:-$HOME/gg_build/tbshape}
WATCH_ROOT=${WATCH_ROOT:-$HOME/gz_runs/turn_band_watch_2026-12-13}
WATCH_DOMAIN=${WATCH_DOMAIN:-92}
REPEATS=${REPEATS:-2}
SLOT1=$HOME/ros2camp/.heavy_run.lock
HOLD_PID=$WATCH_ROOT/hold.pid
TB_SCENE=${TB_SCENE:-pre}
WHEEL_SHAPE=${WHEEL_SHAPE:-sphere}
case $WHEEL_SHAPE in sphere|disc) ;; *) echo "WHEEL_SHAPE must be sphere or disc, got '$WHEEL_SHAPE'" >&2; exit 2 ;; esac
export WATCH_LOCAL_PAD=${WATCH_LOCAL_PAD:-}
export TB_AMCL=${TB_AMCL:-real}  # 사용자 12-13 15:20: 카트 같은 지도 밖 물체가 있는 보기 판은 real이 기본(두 장면 모두 카트가 있다)
case $TB_SCENE in
  pre) SCENE=$HERE/scenes/tb_pre.yaml; SCEN=tb_pre ;;
  drop) SCENE=$REPO/results/2026-12-12/turn_band/scenes/tb_drop.yaml; SCEN=tb_drop ;;
  *) echo "TB_SCENE must be pre or drop, got '$TB_SCENE'" >&2; exit 2 ;;
esac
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
    tag=_amcl$TB_AMCL
    [ "$WHEEL_SHAPE" = sphere ] || tag=${tag}_wheel$WHEEL_SHAPE
    [ -z "$WATCH_LOCAL_PAD" ] || tag=${tag}_pad$WATCH_LOCAL_PAD
    cell=watch_${1}_${TB_SCENE}${tag}_$(date +%m%d_%H%M%S)
    RUN=$WATCH_ROOT/$cell
    mkdir -p "$RUN"
    python3 "$REPO/results/2026-12-11/mppi_a3h/scripts/check_setup.py" --install "$TB_BUILD/install" > "$RUN/check_setup.txt" 2>&1 \
      || { cat "$RUN/check_setup.txt"; say "check_setup failed: stop"; exit 1; }
    python3 "$REPO/results/2026-12-12/turn_band/scripts/tb_check.py" --install "$TB_BUILD/install" > "$RUN/tb_check.txt" 2>&1 \
      || { cat "$RUN/tb_check.txt"; say "tb_check failed: stop"; exit 1; }
    # launch는 설치본 nav2_params.yaml을 바탕으로 쓴다: 그 amcl 블록이 저장소 실물 블록과 같아야 TB_AMCL=real이 "실물과 같게"다
    python3 "$HERE/make_watch_override.py" --amcl-base-errors \
      "$TB_BUILD/install/pode_nav_config/share/pode_nav_config/params/nav2_params.yaml" > "$RUN/amcl_base.txt" 2>&1 \
      || { cat "$RUN/amcl_base.txt"; say "installed amcl block differs from the repo: stop"; exit 1; }
    python3 "$HERE/make_watch_override.py" --out "$RUN/watch_override.yaml" | tee "$RUN/override.txt"
    [ "${PIPESTATUS[0]}" = 0 ] || { say "override check failed: stop"; exit 1; }
    # 곡선 지수가 1이 아니면 그것을 읽는 플러그인이어야 한다(어제 플러그인은 모르는 키를 조용히 넘긴다)
    # 출력 줄의 shape는 반올림된 값이라 쓰지 않고, 쓴 파일에서 정확한 값을 읽는다(Codex 검토 12-13 14:5x)
    read -r shape shape2 < <(python3 "$HERE/make_watch_override.py" --shape-of "$RUN/watch_override.yaml") \
      || { say "cannot read turn_band_shape: stop"; exit 1; }
    if [ "$1" = tb ] && [ "$shape" != 1.0 ] && \
      ! grep -aq 'shape p %.2f' "$TB_BUILD/install/pode_turn_band/lib/libpode_turn_band_plugin.so"; then
      say "TB_SHAPE=$shape but $TB_BUILD has no turn_band_shape plugin (build_tbshape.sh): stop"; exit 1
    fi
    # 꺾인 직선도 같다: 켰으면(knee_deg != 0) 그것을 읽는 플러그인이어야 한다(사용자 12-13 15:20)
    read -r knee < <(python3 "$HERE/make_watch_override.py" --knee-of "$RUN/watch_override.yaml") \
      || { say "cannot read turn_band_knee_deg: stop"; exit 1; }
    if [ "$1" = tb ] && [ "$knee" != 0.0 ] && \
      ! grep -aq 'knee %.3f deg v %.4f' "$TB_BUILD/install/pode_turn_band/lib/libpode_turn_band_plugin.so"; then
      say "TB_KNEE_DEG=$knee but $TB_BUILD has no turn_band_knee plugin (build_tbshape.sh): stop"; exit 1
    fi
    say "$cell: $(tail -1 "$RUN/override.txt" | sed 's/.*yaml //') scene $TB_SCENE controller $CTL repeats $REPEATS domain $WATCH_DOMAIN wheel $WHEEL_SHAPE"
    python3 "$HERE/watch_line.py" --legs "$RUN/legs" --scene "$SCENE" --follow --until "$RUN/END" --parent $$ \
      --out "$RUN/lines.txt" {rl}>&- &
    lp=$!
    # 판이 도는 중 /pode1/amcl 값(SIM_AMCL 여섯 키)을 칸이 끝날 때까지 10 s마다 되풀이해 읽는다(키마다 3번까지 다시 시도).
    # 여섯 키를 다 읽은 묶음만 'set <시각> 키=값 ...' 한 줄로 남긴다. launch를 다시 띄우면 새 노드도 읽힌다(Codex 12-13 15:0x)
    amcl_read() {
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
    pp=
    if [ -n "$WATCH_LOCAL_PAD" ]; then
      pad_read() {  # 판이 도는 중 10 s마다 local footprint_padding(launch를 다시 띄우면 새 노드도 읽힌다)
        local v
        while :; do
          v=$(timeout 20 ros2 param get --no-daemon --spin-time 3 /pode1/local_costmap/local_costmap footprint_padding 2>&1 | tail -1)
          case "$v" in *"value is: "*) echo "set $(date '+%T') footprint_padding=${v##*value is: }" ;; esac
          sleep 10
        done
      }
      pad_read > "$RUN/pad_params.txt" 2>&1 {rl}>&- &
      pp=$!
    fi
    ODOM_HZ=30 ANGULAR_ACCEL=20 TUNE_LOCK= TUNE_OUT_ROOT=$WATCH_ROOT \
      BENCH_BAG_REGEX='^/pode1/(plan|plan_kept|amcl_pose|sim/truth|cmd_vel|tf|tf_static)$' \
      TUNE_LAUNCH_EXTRA="nav_map_variant:=a1 gui:=true rviz:=true wheel_shape:=$WHEEL_SHAPE" \
      bash "$REPO/tools/nav_bench/tune_cell.sh" "$cell" "$WATCH_DOMAIN" "$SCENE" "$SCEN" "$CTL" "$REPEATS" "$RESP" \
      "$RUN/watch_override.yaml" > "$RUN/cell.out" 2>&1
    rc=$?
    touch "$RUN/END"; wait $lp
    kill $ap 2>/dev/null; wait $ap 2>/dev/null
    kill $dp 2>/dev/null; wait $dp 2>/dev/null
    [ -z "$pp" ] || { kill $pp 2>/dev/null; wait $pp 2>/dev/null; }
    # 바퀴 모양: sphere면 반지름 0.028 구가 둘, disc면 길이 0.0015 원통이 둘이고 구는 없다(planner/watch_planner.sh와 같다)
    nsph=$(grep -o 'sphere radius="0.028"' "$RUN/robot_description.txt" 2>/dev/null | wc -l)
    ndisc=$(grep -o 'length="0.0015"' "$RUN/robot_description.txt" 2>/dev/null | wc -l)
    case $WHEEL_SHAPE in
      sphere) [ "$nsph" -ge 2 ] && [ "$ndisc" = 0 ] ;;
      disc) [ "$nsph" = 0 ] && [ "$ndisc" -ge 2 ] ;;
    esac && say "wheel check: OK $WHEEL_SHAPE (sphere 0.028 x$nsph, disc 0.0015 x$ndisc)" \
      || { say "wheel check failed: want $WHEEL_SHAPE, robot_description has sphere 0.028 x$nsph, disc 0.0015 x$ndisc"; rc=1; }
    if [ -n "$WATCH_LOCAL_PAD" ]; then
      if python3 "$HERE/make_watch_override.py" --pad-check "$RUN/pad_params.txt" "$WATCH_LOCAL_PAD" > "$RUN/pad_check.txt" 2>&1; then
        say "$(cat "$RUN/pad_check.txt")"
      else
        say "local pad check failed: $(tail -1 "$RUN/pad_check.txt")"; rc=1
      fi
    fi
    # launch를 다시 띄웠으면 앞 launch 로그가 끝난 시각 뒤에 읽은 묶음이 있어야 새 노드를 확인한 것이다(Codex 2회차 지적 1)
    mapfile -t logs < <(ls -v "$RUN/$SCEN"/launch_*.out 2>/dev/null)  # $1(tb · a3g)은 아래에서 쓰므로 건드리지 않는다
    after=; if [ ${#logs[@]} -gt 1 ]; then prev=${logs[${#logs[@]}-2]}; after=$(date -r "$prev" +%T); fi
    if python3 "$HERE/make_watch_override.py" --amcl-check "$RUN/amcl_params.txt" "$TB_AMCL" ${after:+--after "$after"} \
      > "$RUN/amcl_check.txt" 2>&1; then
      say "$(cat "$RUN/amcl_check.txt") (TB_AMCL=$TB_AMCL)"
    else
      say "amcl param check failed: $(tail -1 "$RUN/amcl_check.txt")"; rc=1
    fi
    if [ "$1" = tb ]; then  # 플러그인이 실제로 읽은 숫자(configure 줄, 마지막 launch 시도의 로그)
      lo=$(ls -v "$RUN/$SCEN"/launch_*.out 2>/dev/null | tail -1)
      cfg=$(grep -m1 -o 'turn band for [^ ]* on (.*)' "$lo" 2>/dev/null)
      say "plugin: ${cfg:-no configure line} (${lo##*/})"
      if [ "$shape" != 1.0 ]; then  # p 1은 어제 플러그인(키를 모름)으로도 같은 출력이라 확인하지 않는다
        case "$cfg" in *"shape p $shape2,"*) ;; *) say "plugin shape check failed: want p $shape2"; rc=1 ;; esac
      fi
      # knee는 플러그인의 라디안 왕복과 printf 꼴을 그대로 따라 맞춘다(끔이면 통과, Codex 12-13 15:2x)
      if ! kc=$(python3 "$HERE/make_watch_override.py" --knee-log-check "$RUN/watch_override.yaml" "$cfg"); then
        say "plugin knee check failed: $kc"; rc=1
      fi
    fi
    if [ -d "$RUN/$SCEN/bag" ]; then
      python3 "$HERE/watch_detail.py" --legs "$RUN/legs" --bag "$RUN/$SCEN/bag" --scene "$SCENE" \
        --override "$RUN/watch_override.yaml" --out "$RUN/lines.txt" \
        2> "$RUN/detail.err" || say "watch_detail failed, see $RUN/detail.err"
    else
      say "no bag in $RUN/$SCEN: detail lines skipped"
    fi
    say "$cell end rc=$rc ($(grep -c ': 제자리 회전' "$RUN/lines.txt" 2>/dev/null || echo 0) legs, see $RUN)"
    return $rc
    ;;
  *) sed -n '2,15p' "$0"; return 2 ;;
esac
}
# 함수 전체를 먼저 읽고, 부르는 줄과 exit도 한 줄이라 main이 돌기 전에 다 읽힌다: 도는 중에 이 파일을 고쳐도
# 끝난 뒤 바뀐 파일의 엉뚱한 자리를 읽지 않는다(12-13 14:52 칸에서 main과 exit가 두 줄이라 그렇게 됐다)
main "$@"; exit $?
