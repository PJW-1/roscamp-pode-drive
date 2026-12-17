#!/usr/bin/env bash
# clean_avoid 판 하나(2026-12-13, 집 PC WSL). 청소 로봇 혼자 장면 s1 · s2 · s3(ca_scenes.SCENES)에 물체를 놓고 한 바퀴.
# 사용(WSL): CA_INSTALL=<install> bash run_ca.sh <장면 s1|s2|s3> <번호> <도메인 70..99>
#   판 폴더 $CA_RUNS/<장면>_<번호>(기본 ~/gz_runs/ca1213/s1_1). 폴더가 이미 있으면 시작하지 않는다(다시 돌 때는 옮기고 부른다).
#   무거운 작업 잠금(HEAVY_LOCK)을 판마다 이 실행기가 쥐고(기다림) 판 끝에 놓는다. 그 밖의 환경 변수는 ca_lib.sh 머리말.
# 한 판: precheck(도메인 빔) → 관제 파라미터 사본(설치본 + ca_scenes.PARAMS 네 키) → ca_mover.py · bag · ros2 launch →
#   launch 뒤 ca_amcl_params.py가 /pode3/amcl 값을 amcl_params.json에 적는다.
#   ca_mover가 끝내면(CLEAN_LAPS_END 3 s 뒤 또는 시뮬 900 s) launch에만 SIGINT → bag 끔 → ca_judge.py.
#   벽시계 상한 CA_WALL_LIMIT_S(기본 1500 s), 메모리 MemAvailable < 1500 MB면 MEMSTOP(무효).
#   pids.txt에 실행기 PID · 시작 시각, 도메인, GZ_PARTITION, launch · bag · ca_mover 묶음 번호를 적는다(stop_ca.sh가 읽는다).
#   실행기는 launch가 일찍 끝나도 다시 띄우지 않는다(한 번 부를 때 한 판).
# 끝 코드: ca_judge.py 그대로(0 합격, 4 불합격, 5 무효 · 도구 오류), 1 설정 · precheck · 잠금 실패, 2 사용법.
#   AMCL(README 1.1): 판 안에 /pode3/amcl 값을 못 읽었으면 0 · 4를 5로, z_hit · z_rand가 실물 값과 다르면 1로 바꾼다.
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
# shellcheck disable=SC1091
. "$HERE/ca_lib.sh"
[ $# = 3 ] || { echo "usage: CA_INSTALL=<install> run_ca.sh <scene s1|s2|s3> <run number> <domain 70..99>"; exit 2; }
SCENE=$1; NUM=$2; DOMAIN=$3
case $NUM in ''|*[!0-9]*) echo "run number must be a number"; exit 2 ;; esac
domain_ok "$DOMAIN" || exit 2
python3 -c "import sys; sys.path.insert(0, '$HERE'); import ca_scenes; ca_scenes.parse_run('${SCENE}_$NUM')" 2>/dev/null \
  || { echo "unknown scene $SCENE (s1, s2, s3)"; exit 2; }
RUN=${SCENE}_$NUM
OUT=$CA_RUNS/$RUN
WALL_LIMIT_S=${CA_WALL_LIMIT_S:-1500}
TOPICS="/central/events /pode3/state /pode3/sim/truth /pode3/cmd_vel /pode3/odom /pode3/plan /pode3/move_plan
/pode3/global_costmap/costmap /pode3/global_costmap/costmap_updates /pode3/scan /pode3/amcl_pose /pode3/lookahead_point"
LAUNCH=(ros2 launch fleet_gz_sim gz.launch.py)
mapfile -t ARGS < <(python3 -c "import sys; sys.path.insert(0, '$HERE'); import ca_scenes as c; print('\n'.join(c.LAUNCH_ARGS))")
ARGS+=("scenario:=$HERE/v7_cleaner_alone.yaml" "fleet_params_file:=$OUT/fleet_params.yaml" "result_dir:=$OUT")
WHEEL=$(wheel_arg) || exit 2
[ -n "$WHEEL" ] && ARGS+=("$WHEEL")
if [ -n "${DRY_RUN:-}" ]; then
  echo "DRY: out $OUT (refuse if it exists), heavy lock $HEAVY_LOCK, domain $DOMAIN, install ${CA_INSTALL:-<unset>}"
  echo "DRY: python3 $HERE/ca_mover.py --run $RUN --out $OUT"
  python3 "$HERE/ca_mover.py" --run "$RUN" --dry-run | sed 's/^/DRY:   /'
  echo "DRY: ros2 bag record -o $OUT/bag -s mcap" $TOPICS
  echo "DRY: ${LAUNCH[*]} ${ARGS[*]}"
  echo "DRY: python3 $HERE/ca_amcl_params.py --out $OUT"
  echo "DRY: python3 $HERE/ca_judge.py $OUT --json $OUT/judge.json"
  exit 0
fi
need_install || exit 1
# 판 폴더를 -p 없이 만들어 이미 있으면(같은 판을 동시에 부른 것 포함) 잠금을 쥐기 전에 멈춘다
mkdir -p "$(dirname "$OUT")" || exit 1
mkdir "$OUT" 2>/dev/null || { echo "$OUT exists or cannot be made: not starting (move it aside to run again)"; exit 2; }
LOG=$OUT/run_ca.log
printf 'runner %s %s\ndomain %s\n' "$$" "$(start_time $$)" "$DOMAIN" > "$OUT/pids.txt"
trap 'say "signal: stopping"; stop_all "$OUT"; kill "${apid:-}" 2>/dev/null; heavy_unlock; exit 130' INT TERM HUP
heavy_lock || exit 1
wait_other_gz
fail() { say "$*"; echo "setup failed: $*" >> "$OUT/run_meta.txt"; heavy_unlock; exit 1; }
ros_env "$DOMAIN" "ca_${RUN}_$$" > /dev/null || fail "ros env failed"
echo "partition $GZ_PARTITION" >> "$OUT/pids.txt"
precheck "$DOMAIN" > "$OUT/precheck.txt" 2>&1 || fail "precheck failed: $(tail -n 1 "$OUT/precheck.txt")"
make_params "$OUT/fleet_params.yaml" > "$OUT/params_check.txt" 2>&1 || fail "params: $(tail -n 2 "$OUT/params_check.txt")"
launch_arg_declared cleaner_plan_keep >> "$OUT/params_check.txt" 2>&1 || fail "installed gz.launch.py has no cleaner_plan_keep"
if [ -n "$WHEEL" ]; then
  launch_arg_declared wheel_shape >> "$OUT/params_check.txt" 2>&1 || fail "installed gz.launch.py has no wheel_shape"
fi
CODE=$(git -C "$HERE" rev-parse HEAD 2>/dev/null || echo unknown)
{
  echo "[$RUN] start $(date -Is) scene=$SCENE domain=$DOMAIN partition=$GZ_PARTITION install=$CA_INSTALL kit=$CODE"
  echo "launch: ${LAUNCH[*]} ${ARGS[*]}"
  cat "$OUT/params_check.txt"
  grep -E "^clean_(avoid|edge_every|edge_corner_radius_m|max_laps|edge_gap_m|edge_end_in_m):" "$OUT/fleet_params.yaml"
} >> "$OUT/run_meta.txt"
env | grep -E '^(ROS_|GZ_|RMW_|GALLIUM)' | sort > "$OUT/env.txt"
t0=$(date +%s)
# 감시 도구와 bag을 launch 앞에 띄운다(첫 CLEAN_LAP_START를 놓치지 않게, 12-11 lap 도구와 같다). 잠금 fd는 넘기지 않는다
setsid python3 "$HERE/ca_mover.py" --run "$RUN" --out "$OUT" > "$OUT/ca_mover.log" 2>&1 7>&- &
wpid=$!
echo "mover $wpid" >> "$OUT/pids.txt"
# shellcheck disable=SC2086
setsid ros2 bag record -o "$OUT/bag" -s mcap $TOPICS > "$OUT/bag.log" 2>&1 7>&- &
bpid=$!
echo "bag $bpid" >> "$OUT/pids.txt"
sleep 5
setsid "${LAUNCH[@]}" "${ARGS[@]}" > "$OUT/launch.log" 2>&1 7>&- &
lpid=$!
echo "launch $lpid" >> "$OUT/pids.txt"
# /pode3/amcl 파라미터(z_hit · z_rand 등)를 판 중에 읽어 amcl_params.json에 적는다(사용자 12-13 15:25, 기록 · 실물 값 확인)
setsid python3 "$HERE/ca_amcl_params.py" --out "$OUT" > "$OUT/amcl_params.log" 2>&1 7>&- &
apid=$!
echo "amcl_params $apid" >> "$OUT/pids.txt"
say "[$RUN] started: mover $wpid bag $bpid launch $lpid"
echo "# t_s mem_available_mb" > "$OUT/mem.txt"
why=""
while :; do
  el=$(( $(date +%s) - t0 ))
  avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  echo "$el $avail" >> "$OUT/mem.txt"
  if ! kill -0 "$wpid" 2>/dev/null; then why="mover ended"; break; fi
  if ! kill -0 "$lpid" 2>/dev/null; then why="launch ended early"; break; fi
  if [ "$avail" -lt 1500 ]; then why="MEMSTOP MemAvailable ${avail} MB"; break; fi
  if [ "$el" -ge "$WALL_LIMIT_S" ]; then why="wall limit ${WALL_LIMIT_S} s"; break; fi
  sleep 5
done
echo "[$RUN] end after $(( $(date +%s) - t0 ))s $(date -Is): $why" >> "$OUT/run_meta.txt"
say "[$RUN] $why, stopping"
stop_all "$OUT"
kill -0 "$apid" 2>/dev/null && { kill "$apid"; echo "[$RUN] amcl params reader still running at the end: stopped" >> "$OUT/run_meta.txt"; }
echo "[$RUN] amcl $(head -c 700 "$OUT/amcl_params.json" 2>/dev/null || echo 'not read')" >> "$OUT/run_meta.txt"
left=$(leftover_in_domain "$DOMAIN")
[ -n "$left" ] && { echo "[$RUN] left in domain $DOMAIN after stop: $left" >> "$OUT/run_meta.txt"; say "leftover: $left"; }
heavy_unlock
python3 "$HERE/ca_judge.py" "$OUT" --json "$OUT/judge.json" > "$OUT/judge.txt" 2> "$OUT/judge.err"; rc=$?
say "[$RUN] judge rc=$rc $(head -c 400 "$OUT/judge.txt")"
am=$(python3 "$HERE/ca_amcl_params.py" --status "$OUT/amcl_params.json" 2>/dev/null)
case $am in  # README 1.1: z_hit · z_rand가 실물 값과 다르면 설정 실패(1), 판 안에 못 읽었으면 무효(5)
  match) ;;
  differ) say "[$RUN] AMCL z_hit or z_rand differ from the real values: setup failure (exit 1)"; echo "[$RUN] AMCL differ: exit 1" >> "$OUT/run_meta.txt"; rc=1 ;;
  *) if [ "$rc" = 0 ] || [ "$rc" = 4 ]; then say "[$RUN] AMCL values not read in the run: invalid (exit 5)"; echo "[$RUN] AMCL not read: exit 5" >> "$OUT/run_meta.txt"; rc=5; fi ;;
esac
exit $rc
