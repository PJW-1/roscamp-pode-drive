#!/usr/bin/env bash
# PC만 미리 돌리기: PC Gazebo 스택(headless, 도메인 65, pode1)에 run_g.sh의 PC 쪽 명령을 실제로 보낸다.
#   source /opt/ros/jazzy/setup.bash && source ~/ros2camp/wt/mppi-0b6-run-ws/install/setup.bash
#   results/2026-12-03/mppi_0b6/real_plan/scripts/pc_sim_dry.sh
# 순서: overrides 만들기 → 스택 띄우기 → Nav2 active까지 기다림 → PC bag → PC_SIM=1 run_g.sh(L1 · G · RPP 한 묶음씩)
#   → bag · 스택 SIGINT 정리 → real_legs.py · g_valid.py → 한 줄 결과. 전체 10분 제한.
# 잠금(~/ros2camp/.heavy_run.lock)은 건드리지 않는다(부르는 쪽이 쥔다). 이 스크립트가 띄운 프로세스 그룹만 정리한다.
# 다르게: OUT=<기록 폴더> BLOCKS=3 pc_sim_dry.sh
set -u
here=$(dirname "$(readlink -f "$0")")
plan=$(dirname "$here")
REPO=$(cd "$here/../../../../.." && pwd)
OUT=${OUT:-$HOME/ros2camp/mppi_g_pc_sim_$(date +%m%d_%H%M%S)}
BLOCKS=${BLOCKS:-3}
NS=pode1
LIMIT_S=600
END=$((SECONDS + LIMIT_S))
# 시뮬 격리: 도메인 65, 이 PC 안에서만 찾음, Fast DDS, 서버 · 피어 설정 없음
export ROS_DOMAIN_ID=65 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
  FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
[ -e "$OUT" ] && { echo "OUT $OUT exists"; exit 2; }
mkdir -p "$OUT" || exit 1
log="$OUT/pc_sim_dry.log"
say() { echo "$(date +%T) $*" | tee -a "$log"; }
left() { echo $((END - SECONDS)); }
timeout 20 ros2 pkg prefix pode_delay_comp > /dev/null 2>&1 || { say "pode_delay_comp가 안 깔렸다(install을 source)"; exit 2; }
timeout 20 ros2 pkg prefix fleet_gz_sim > /dev/null 2>&1 || { say "fleet_gz_sim이 안 깔렸다(install을 source)"; exit 2; }

LPID=; BPID=
# 우리 그룹만 INT → (기다림) → TERM → KILL
stop_group() {  # PGID 이름 기다림(s)
  local g=$1 n
  [ -n "$g" ] || return 0
  kill -0 -- "-$g" 2> /dev/null || return 0
  kill -INT -- "-$g" 2> /dev/null
  for n in $(seq $(($3 * 2))); do kill -0 -- "-$g" 2> /dev/null || { say "$2 정지"; return 0; }; sleep 0.5; done
  say "$2: INT 뒤에도 남아 TERM"; kill -TERM -- "-$g" 2> /dev/null; sleep 5
  kill -0 -- "-$g" 2> /dev/null && { say "$2: TERM 뒤에도 남아 KILL"; kill -KILL -- "-$g" 2> /dev/null; }
  return 0
}
cleanup() {
  trap - EXIT; trap '' INT TERM
  stop_group "$BPID" "bag" 20
  stop_group "$LPID" "시뮬 스택" 30
}
trap cleanup EXIT
trap 'say "중단"; exit 130' INT TERM

# ---- overrides: 실물과 같은 이름의 L1 · G(with_mppi_g) ----
python3 "$plan/make_pc_sim_overrides.py" --out "$OUT/overrides.yaml" | tee -a "$log" || exit 1

# ---- 스택: 응답 노드 · 각가속도 · odom 30 Hz는 tune_cell.sh · run_bench.sh와 같은 인자 ----
say "스택 띄움(도메인 $ROS_DOMAIN_ID, $NS, P-1)"
( cd "$OUT" && exec setsid env GZ_PARTITION="pc_sim_dry_$$" ros2 launch fleet_gz_sim one_pode.launch.py \
    gui:=false rviz:=false fsm:=false start:=P-1 namespace:=$NS lidar_noise:=0.003 \
    nav_overrides:="$OUT/overrides.yaml" mppi_auto:=false \
    cmd_response:=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072 \
    sim_angular_accel:=20 sim_odom_hz:=30 > "$OUT/launch_sim.out" 2>&1 < /dev/null ) &
LPID=$!
ok=0
while [ "$(left)" -gt 420 ]; do
  kill -0 "$LPID" 2> /dev/null || { say "스택이 끝났다(launch_sim.out)"; break; }
  if timeout 10 ros2 lifecycle get "/$NS/bt_navigator" 2> /dev/null | grep -q "^active" &&
     timeout 10 ros2 lifecycle get "/$NS/controller_server" 2> /dev/null | grep -q "^active"; then ok=1; break; fi
  sleep 3
done
[ $ok = 1 ] || { say "결과: Nav2가 뜨지 않았다(180 s). $OUT/launch_sim.out"; exit 1; }
say "Nav2 active ($((SECONDS)) s)"
sleep 5  # AMCL 첫 자세

# ---- PC bag(로봇 bag_record.sh 대신). 수신 시각 = 벽시계(launch 로그 시각과 같은 시계) ----
topics="scan|odom|cmd_vel|amcl_pose|plan|plan_kept|tf|tf_static|FollowPathMPPI/compute_ms|FollowPathMPPI_G/compute_ms|FollowPathMPPI_G/delay_comp_pred|controller_selector|navigate_to_pose/_action/status"
( exec setsid ros2 bag record -s mcap --include-hidden-topics -o "$OUT/bag" -e "^/$NS/($topics)$" \
    > "$OUT/bag.out" 2>&1 < /dev/null ) &
BPID=$!
for _ in $(seq 40); do compgen -G "$OUT/bag/*.mcap" > /dev/null && break; sleep 0.5; done
compgen -G "$OUT/bag/*.mcap" > /dev/null || { say "결과: bag이 열리지 않았다($OUT/bag.out)"; exit 1; }
sleep 3

# ---- run_g.sh PC 쪽 명령 ----
say "PC_SIM=1 run_g.sh (묶음 $BLOCKS개, 남은 $(left) s)"
PC_SIM=1 NS=$NS BLOCKS=$BLOCKS TAG=pcsim OUT_DIR="$OUT" timeout -s INT -k 20 $(( $(left) - 90 )) \
  bash "$here/run_g.sh" 2>&1 | tee -a "$log"
rc=${PIPESTATUS[0]}
say "run_g.sh 종료 코드 $rc"
sleep 3
cleanup
trap - EXIT

# ---- 분석: 남은 시간 안에서만 ----
lrc=124; grc=124  # 시간이 없으면 건너뜀
if [ "$(left)" -gt 2 ]; then timeout $(( $(left) / 2 )) python3 "$plan/real_legs.py" --bag "$OUT/bag" --legs "$OUT/legs_pcsim.csv" --ns "/$NS" \
  --log "$OUT/launch_sim.out" --out-dir "$OUT/analysis" > "$OUT/real_legs.out" 2>&1; lrc=$?; fi
if [ "$(left)" -gt 1 ]; then timeout $(left) python3 "$REPO/results/2026-12-03/mppi_0b6/sim/g_valid.py" --run "$OUT" --ns "/$NS" \
  --name FollowPathMPPI_G --others FollowPathMPPI > "$OUT/g_valid.json" 2> "$OUT/g_valid.err"; grc=$?; fi
line=$(grep -h "delay_comp FollowPathMPPI_G:" "$OUT/launch_sim.out" | tail -1)
summary=$(python3 - "$OUT/analysis/summary.json" <<'EOF' 2>/dev/null
import json, sys
s = json.load(open(sys.argv[1]))
print(" | ".join(f"{c}: {v['n']}구간 {v['succeeded']} SUCCEEDED, 고른 대로 {v['n'] - v['selection_bad']}"
                 for c, v in sorted(s.items())))
EOF
)
say "결과: run_g $rc, real_legs $lrc, g_valid $grc | ${summary:-구간 요약 없음(real_legs.out)} | 요약 줄 $([ -n "$line" ] && echo 있음 || echo 없음)"
[ -n "$line" ] && say "$line"
say "기록: $OUT ($((SECONDS)) s)"
[ "$rc" = 0 ] && [ "$lrc" = 0 ] && [ "$grc" = 0 ] && [ -n "$line" ]
