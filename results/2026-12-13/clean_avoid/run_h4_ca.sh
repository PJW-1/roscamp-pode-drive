#!/usr/bin/env bash
# H4 판 하나를 clean_avoid 값으로(2026-12-13, 집 PC WSL): 운반 pode1 · pode2 + 청소 pode3, gz_v7(주문 8건), headless.
# 12-11 narrow_gap_costmap/scripts/h4/run_h4.sh의 한 판(one)을 옮겼다. 바꾼 것:
#   - 관제 파라미터 사본은 run_ca.sh와 같은 네 키(ca_scenes.PARAMS: clean_avoid true, clean_edge_every 1,
#     clean_edge_corner_radius_m 0.12, clean_max_laps 1). run_h4.sh는 clean_max_laps만 바꿨다
#   - launch 인자에 cleaner_plan_keep:=false를 더했다(그 밖은 run_h4.sh와 같다)
#   - 한 번 부를 때 한 판, 무효 판을 다시 돌지 않는다(무효면 끝 코드 5, 폴더를 옮기고 다시 부른다). 가드(gz_guard.sh)는 쓰지 않는다
#   - 무거운 작업 잠금을 판마다 이 실행기가 쥐고 놓는다(ca_lib.sh)
# 판 끝 조건은 run_h4.sh와 같다: scenario_monitor가 summary.json을 쓰면 launch가 스스로 끝남(30 s 안에 안 끝나면 끊음),
#   출고 8건 + 첫 CLEAN_LAP_DONE 뒤 140 s에도 summary.json이 없으면 끊음, 벽시계 1500 s, MemAvailable < 1500 MB면 MEMSTOP.
# 사용(WSL): CA_INSTALL=<install> bash run_h4_ca.sh <번호> <도메인 70..99>   판 폴더 $CA_RUNS/h4/<번호>_on
#   (h4_judge.py가 판 폴더 이름 첫 마디를 번호로 읽는다)
# 끝 코드: h4ca_judge.py 그대로(0 합격, 4 불합격, 5 무효 · 도구 오류), 1 설정 · precheck · 잠금 실패, 2 사용법.
#   AMCL(README 1.1): 판 안에 /pode3/amcl 값을 못 읽었으면 0 · 4를 5로, z_hit · z_rand가 실물 값과 다르면 1로 바꾼다.
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
# shellcheck disable=SC1091
. "$HERE/ca_lib.sh"
[ $# = 2 ] || { echo "usage: CA_INSTALL=<install> run_h4_ca.sh <run number> <domain 70..99>"; exit 2; }
NUM=$1; DOMAIN=$2
case $NUM in ''|*[!0-9]*) echo "run number must be a number"; exit 2 ;; esac
domain_ok "$DOMAIN" || exit 2
LIMIT_S=1500
SUMMARY_WAIT_S=120
OUT=$CA_RUNS/h4/${NUM}_on
LAUNCH=(ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 gui:=false
        rviz:=none fleet_record:=true cleaner_follow_wall:=false cleaner_plan_keep:=false
        "fleet_params_file:=$OUT/h4_fleet_params.yaml" "result_dir:=$OUT")
WHEEL=$(wheel_arg) || exit 2
[ -n "$WHEEL" ] && LAUNCH+=("$WHEEL")
TOPICS="/central/events /pode1/state /pode2/state /pode3/state
/pode1/move_plan /pode2/move_plan /pode3/move_plan
/pode1/plan_kept /pode2/plan_kept /pode3/plan_kept /pode1/plan /pode2/plan /pode3/plan
/pode1/global_costmap/costmap /pode2/global_costmap/costmap /pode3/global_costmap/costmap
/pode1/global_costmap/costmap_updates /pode2/global_costmap/costmap_updates /pode3/global_costmap/costmap_updates
/pode1/local_costmap/costmap /pode2/local_costmap/costmap /pode3/local_costmap/costmap
/pode1/scan /pode2/scan /pode3/scan /tf /tf_static
/pode1/tf /pode2/tf /pode3/tf /pode1/tf_static /pode2/tf_static /pode3/tf_static
/pode1/sim/truth /pode2/sim/truth /pode3/sim/truth
/pode1/amcl_pose /pode2/amcl_pose /pode3/amcl_pose
/pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel"
if [ -n "${DRY_RUN:-}" ]; then
  echo "DRY: out $OUT (refuse if it exists), heavy lock $HEAVY_LOCK, domain $DOMAIN, install ${CA_INSTALL:-<unset>}"
  echo "DRY: ros2 bag record -o $OUT/bag -s mcap" $TOPICS
  echo "DRY: ${LAUNCH[*]}"
  echo "DRY: python3 $HERE/ca_amcl_params.py --out $OUT"
  echo "DRY: python3 $HERE/h4ca_judge.py $OUT --json $OUT/judge.json"
  exit 0
fi
need_install || exit 1
# 판 폴더를 -p 없이 만들어 이미 있으면(같은 판을 동시에 부른 것 포함) 잠금을 쥐기 전에 멈춘다
mkdir -p "$(dirname "$OUT")" || exit 1
mkdir "$OUT" 2>/dev/null || { echo "$OUT exists or cannot be made: not starting (move it aside to run again)"; exit 2; }
LOG=$OUT/run_h4_ca.log
printf 'runner %s %s\ndomain %s\n' "$$" "$(start_time $$)" "$DOMAIN" > "$OUT/pids.txt"
trap 'say "signal: stopping"; stop_all "$OUT"; kill "${apid:-}" 2>/dev/null; heavy_unlock; exit 130' INT TERM HUP
heavy_lock || exit 1
fail() { say "$*"; echo "setup failed: $*" >> "$OUT/run_meta.txt"; heavy_unlock; exit 1; }
ros_env "$DOMAIN" "ca_h4_${NUM}_$$" > /dev/null || fail "ros env failed"
echo "partition $GZ_PARTITION" >> "$OUT/pids.txt"
band=$(python3 -c "import fleet_core.common.params as p; print(p.load_params().clean_band_from_plan)" 2>&1)
[ "$band" = True ] || fail "installed default clean_band_from_plan is not True ($band)"
precheck "$DOMAIN" > "$OUT/precheck.txt" 2>&1 || fail "precheck failed: $(tail -n 1 "$OUT/precheck.txt")"
make_params "$OUT/h4_fleet_params.yaml" > "$OUT/params_check.txt" 2>&1 || fail "params: $(tail -n 2 "$OUT/params_check.txt")"
launch_arg_declared cleaner_plan_keep >> "$OUT/params_check.txt" 2>&1 || fail "installed gz.launch.py has no cleaner_plan_keep"
if [ -n "$WHEEL" ]; then
  launch_arg_declared wheel_shape >> "$OUT/params_check.txt" 2>&1 || fail "installed gz.launch.py has no wheel_shape"
fi
CODE=$(git -C "$HERE" rev-parse HEAD 2>/dev/null || echo unknown)
t0=$(date +%s)
{
  # h4_judge.guard_stops가 "] start <ISO>"를, team_dev_sync g4_judge가 "domain=<d> "를 읽는다
  echo "[${NUM}_on] start $(date -Is) full build=$CA_INSTALL domain=$DOMAIN partition=$GZ_PARTITION kit=$CODE"
  echo "launch: ${LAUNCH[*]}"
  cat "$OUT/params_check.txt"
  grep -E "^clean_(avoid|edge_every|edge_corner_radius_m|max_laps|edge_gap_m):" "$OUT/h4_fleet_params.yaml"
} >> "$OUT/run_meta.txt"
env | grep -E '^(ROS_|GZ_|RMW_|GALLIUM)' | sort > "$OUT/env.txt"
cd "$OUT" || fail "cd $OUT"
setsid "${LAUNCH[@]}" > "$OUT/launch.log" 2>&1 7>&- &
lpid=$!
# shellcheck disable=SC2086
setsid ros2 bag record -o "$OUT/bag" -s mcap $TOPICS > "$OUT/bag.log" 2>&1 7>&- &
bpid=$!
printf 'bag %s\nlaunch %s\n' "$bpid" "$lpid" >> "$OUT/pids.txt"
# /pode3/amcl 파라미터(z_hit · z_rand 등)를 판 중에 읽어 amcl_params.json에 적는다(사용자 12-13 15:25, 기록 · 실물 값 확인)
setsid python3 "$HERE/ca_amcl_params.py" --out "$OUT" > "$OUT/amcl_params.log" 2>&1 7>&- &
apid=$!
echo "amcl_params $apid" >> "$OUT/pids.txt"
say "[${NUM}_on] started: bag $bpid launch $lpid"
echo "# t_s mem_available_mb" > "$OUT/mem.txt"
done_at=; sum_at=
while kill -0 "$lpid" 2>/dev/null; do
  now=$(date +%s)
  avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  echo "$(( now - t0 )) $avail" >> "$OUT/mem.txt"
  if [ "$avail" -lt 1500 ]; then
    echo "[${NUM}_on] MEMSTOP MemAvailable ${avail} MB" | tee -a "$OUT/run_meta.txt"; stop_launch "$OUT"; break
  fi
  if [ $(( now - t0 )) -ge "$LIMIT_S" ]; then
    echo "[${NUM}_on] stop at the ${LIMIT_S} s limit" | tee -a "$OUT/run_meta.txt"; stop_launch "$OUT"; break
  fi
  if [ -e "$OUT/summary.json" ]; then
    [ -n "$sum_at" ] || { sum_at=$now; echo "[${NUM}_on] scenario finished (summary.json) at $(( now - t0 ))s" | tee -a "$OUT/run_meta.txt"; }
    if [ $(( now - sum_at )) -ge 30 ]; then
      echo "[${NUM}_on] stop: launch still running 30 s after summary.json" | tee -a "$OUT/run_meta.txt"; stop_launch "$OUT"; break
    fi
  fi
  f=$OUT/fleet_record.jsonl
  if [ -z "$sum_at" ] && [ -e "$f" ]; then
    ships=$(grep -c '"status": "SHIPPED"' "$f"); lap=$(grep -c '"code": "CLEAN_LAP_DONE"' "$f")
    if [ "$ships" -ge 8 ] && [ "$lap" -ge 1 ]; then
      [ -n "$done_at" ] || done_at=$now
      if [ $(( now - done_at )) -ge $(( 20 + SUMMARY_WAIT_S )) ]; then
        echo "[${NUM}_on] stop: ships $ships, laps $lap, no summary.json $(( 20 + SUMMARY_WAIT_S )) s after" | tee -a "$OUT/run_meta.txt"
        stop_launch "$OUT"; break
      fi
    fi
  fi
  sleep 2
done
wait "$lpid"; rc=$?
echo "[${NUM}_on] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$OUT/run_meta.txt"
stop_all "$OUT"
kill -0 "$apid" 2>/dev/null && { kill "$apid"; echo "[${NUM}_on] amcl params reader still running at the end: stopped" >> "$OUT/run_meta.txt"; }
echo "[${NUM}_on] amcl $(head -c 700 "$OUT/amcl_params.json" 2>/dev/null || echo 'not read')" >> "$OUT/run_meta.txt"
for fn in summary.json safety.json events.csv fleet_check.json; do
  if [ -s "$OUT/$fn" ]; then echo "[${NUM}_on] file $fn ok"; else echo "[${NUM}_on] file $fn MISSING"; fi
done | tee -a "$OUT/run_meta.txt"
left=$(leftover_in_domain "$DOMAIN")
[ -n "$left" ] && { echo "[${NUM}_on] left in domain $DOMAIN after stop: $left" >> "$OUT/run_meta.txt"; say "leftover: $left"; }
heavy_unlock
python3 "$HERE/h4ca_judge.py" "$OUT" --json "$OUT/judge.json" > "$OUT/judge.txt" 2> "$OUT/judge.err"; jrc=$?
say "[${NUM}_on] judge rc=$jrc $(tail -n 1 "$OUT/judge.txt" | head -c 400)"
am=$(python3 "$HERE/ca_amcl_params.py" --status "$OUT/amcl_params.json" 2>/dev/null)
case $am in  # README 1.1: z_hit · z_rand가 실물 값과 다르면 설정 실패(1), 판 안에 못 읽었으면 무효(5)
  match) ;;
  differ) say "[${NUM}_on] AMCL z_hit or z_rand differ from the real values: setup failure (exit 1)"; echo "[${NUM}_on] AMCL differ: exit 1" >> "$OUT/run_meta.txt"; jrc=1 ;;
  *) if [ "$jrc" = 0 ] || [ "$jrc" = 4 ]; then say "[${NUM}_on] AMCL values not read in the run: invalid (exit 5)"; echo "[${NUM}_on] AMCL not read: exit 5" >> "$OUT/run_meta.txt"; jrc=5; fi ;;
esac
exit $jrc
