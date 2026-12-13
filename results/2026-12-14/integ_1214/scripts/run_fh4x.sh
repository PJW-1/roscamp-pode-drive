#!/usr/bin/env bash
# 마지막 H4 판 하나(창 2, 사용자 12-13 18:30 지시 C): 운반 pode1 · pode2 + 청소 pode3, gz_v7(주문 8건), headless,
# release/demo-1214b 끝 빌드에 월요일 설정을 모두 건다.
# 창 1 results/2026-12-13/clean_avoid/run_h4_ca.sh(ae4fdb0a1)의 한 판을 옮겼다. 바꾼 것:
#   - 관제 파라미터 사본은 FH4_PARAMS(월요일 프로필로 실물 키트가 만든 사본, fh4_batch.sh가 R0에서 만든다)를 그대로 쓴다.
#     설치본 기본과 다른 키는 params_check.txt에 적고 fh4_judge.py가 R0의 차이와 같은지 본다
#   - launch 인자 goal_controller:=FH4_GOAL(운반 로봇만 A3g, 청소 로봇은 그대로). 판 중에 ctl_probe.py가 로봇마다
#     controller_plugins와 행동 트리 사본의 default_controller를 읽어 ctl_probe.json에 적는다
#   - 셋째 인자로 장면(s2)을 주면 ca_mover.py --hold로 카트를 놓고 판 끝까지 둔다(창 1 s2 자리 · 크기)
#   - 판정은 fh4_judge.py(판 전 기준 README 2절)
# 그대로인 것: cleaner_plan_keep:=false, 바퀴(CA_WHEEL), AMCL 읽기(ca_amcl_params.py), 판 끝 조건(summary.json · 출고 8건 +
#   첫 CLEAN_LAP_DONE 뒤 140 s · 벽시계 1500 s · MemAvailable < 1500 MB면 MEMSTOP), 무거운 작업 잠금을 판마다 쥐고 놓음.
# 사용(WSL): CA_INSTALL=<install> CA_RUNS=<뿌리> FH4_PARAMS=<yaml> FH4_GOAL=<블록> FH4_WANT=<R0 params_check.json>
#            FH4_CLEAN_AVOID=on|off [CA_WHEEL=real] bash run_fh4.sh <번호> <도메인 70..99> [s2]   판 폴더 $CA_RUNS/h4/<번호>_on
# 판 프로세스(launch · bag · mover · 읽기 도구)에는 fd 7(칸 1 잠금)과 fd 8(fh4_batch.sh의 빌드 잠금)을 넘기지 않는다.
# 끝 코드: fh4_judge.py run 그대로(0 합격, 4 불합격, 3 판정 못 함, 5 무효), 1 설정 · precheck · 잠금 실패, 2 사용법.
HERE=/mnt/c/Users/pjw/ros2camp/wt/final-h4/results/2026-12-13/final_h4
# shellcheck disable=SC1091
. "$HERE/ca_lib.sh"
{ [ $# = 2 ] || [ $# = 3 ]; } || { echo "usage: run_fh4.sh <run number> <domain 70..99> [s2|dock]"; exit 2; }
NUM=$1; DOMAIN=$2; SCENE=${3:-}
case $NUM in ''|*[!0-9]*) echo "run number must be a number"; exit 2 ;; esac
case $SCENE in ""|s2|dock) ;; *) echo "scene must be empty, s2 or dock (got '$SCENE')"; exit 2 ;; esac
domain_ok "$DOMAIN" || exit 2
[ -f "${FH4_PARAMS:-}" ] || { echo "FH4_PARAMS must be the Monday fleet params copy (got '${FH4_PARAMS:-}')"; exit 2; }
[ -f "${FH4_WANT:-}" ] || { echo "FH4_WANT must be the R0 params_check.json (got '${FH4_WANT:-}')"; exit 2; }
[ -n "${FH4_GOAL:-}" ] || { echo "FH4_GOAL must be a goal controller block name"; exit 2; }
case ${FH4_CLEAN_AVOID:-} in on|off) ;; *) echo "FH4_CLEAN_AVOID must be on or off (got '${FH4_CLEAN_AVOID:-}')"; exit 2 ;; esac
LIMIT_S=1500
SUMMARY_WAIT_S=120
OUT=$CA_RUNS/h4/${NUM}_on
LAUNCH=(ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 gui:=false
        rviz:=none fleet_record:=true cleaner_follow_wall:=false cleaner_plan_keep:=false
        "goal_controller:=$FH4_GOAL" "fleet_params_file:=$OUT/h4_fleet_params.yaml" "result_dir:=$OUT")
WHEEL=$(wheel_arg) || exit 2
[ -n "$WHEEL" ] && LAUNCH+=("$WHEEL")
# 12-14 통합 판: 새 기능을 켜는 launch 인자(예: keepout_from_fleet:=true)
[ -n "${FH4_EXTRA:-}" ] && read -r -a _extra <<< "$FH4_EXTRA" && LAUNCH+=("${_extra[@]}")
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
  echo "DRY: params $FH4_PARAMS want $FH4_WANT"
  [ "$SCENE" = s2 ] && echo "DRY: python3 $HERE/ca_mover.py --run ${SCENE}_${NUM} --out $OUT --hold"
  echo "DRY: ros2 bag record -o $OUT/bag -s mcap" $TOPICS
  echo "DRY: ${LAUNCH[*]}"
  echo "DRY: python3 $HERE/ca_amcl_params.py --out $OUT"
  echo "DRY: python3 $HERE/ctl_probe.py --out $OUT --goal $FH4_GOAL"
  echo "DRY: python3 $HERE/ca_amcl_params.py --node /pode1/amcl --out $OUT/amcl_pode1 (and pode2)"
  echo "DRY: python3 $HERE/fh4_judge.py run $OUT --src <install>/.. --want $FH4_WANT --clean-avoid $FH4_CLEAN_AVOID${SCENE:+ --scene $SCENE}"
  exit 0
fi
need_install || exit 1
SRC=$(cd "$CA_INSTALL/.." && pwd) || exit 1
# 판 폴더를 -p 없이 만들어 이미 있으면(같은 판을 동시에 부른 것 포함) 잠금을 쥐기 전에 멈춘다
mkdir -p "$(dirname "$OUT")" || exit 1
mkdir "$OUT" 2>/dev/null || { echo "$OUT exists or cannot be made: not starting (move it aside to run again)"; exit 2; }
LOG=$OUT/run_fh4.log
printf 'runner %s %s\ndomain %s\n' "$$" "$(start_time $$)" "$DOMAIN" > "$OUT/pids.txt"
ppid_probe=""
amcl_more=""
# shellcheck disable=SC2086
trap 'say "signal: stopping"; stop_all "$OUT"; kill "${apid:-}" "${ppid_probe:-}" $amcl_more 2>/dev/null; heavy_unlock; exit 130' INT TERM HUP
# 보기 판이 먼저 돌도록 묶음을 쉬게 한다: 이 파일이 있으면 잠금 전에 기다린다(12-14 사용자 "보여줘봐")
while [ -e "$HOME/ros2camp/.integ_pause" ]; do sleep 5; done
heavy_lock || exit 1
fail() { say "$*"; echo "setup failed: $*" >> "$OUT/run_meta.txt"; heavy_unlock; exit 1; }
ros_env "$DOMAIN" "fh4_${NUM}_$$" > /dev/null || fail "ros env failed"
echo "partition $GZ_PARTITION" >> "$OUT/pids.txt"
band=$(python3 -c "import fleet_core.common.params as p; print(p.load_params().clean_band_from_plan)" 2>&1)
[ "$band" = True ] || fail "installed default clean_band_from_plan is not True ($band)"
precheck "$DOMAIN" > "$OUT/precheck.txt" 2>&1 || fail "precheck failed: $(tail -n 1 "$OUT/precheck.txt")"
cp "$FH4_PARAMS" "$OUT/h4_fleet_params.yaml" || fail "cannot copy $FH4_PARAMS"
python3 - "$OUT/h4_fleet_params.yaml" > "$OUT/params_check.txt" 2>&1 <<'PY' || fail "params: $(tail -n 2 "$OUT/params_check.txt")"
import json
import sys
from dataclasses import asdict
import fleet_core.common.params as p
a, b = asdict(p.load_params(p.DEFAULT_PARAMS)), asdict(p.load_params(sys.argv[1]))
diff = {k: [a[k], b[k]] for k in a if a[k] != b[k]}
print("params src", p.DEFAULT_PARAMS)
print("params diff " + json.dumps(diff, sort_keys=True))
# 판이 실제로 읽는 clean_avoid 값(빌드에 키가 없으면 MISSING). fh4_judge.py가 FH4_CLEAN_AVOID와 대조한다
print("params clean_avoid", getattr(p.load_params(sys.argv[1]), "clean_avoid", "MISSING"))
# 판이 실제로 읽는 dock_front 값: 도킹 판(scene dock)만 True여야 한다(fh4_judge.py dock_front_ok)
print("params dock_front", p.load_params(sys.argv[1]).dock_front)
PY
for arg in cleaner_plan_keep goal_controller; do
  launch_arg_declared "$arg" >> "$OUT/params_check.txt" 2>&1 || fail "installed gz.launch.py has no $arg"
done
if [ -n "$WHEEL" ]; then
  launch_arg_declared wheel_shape >> "$OUT/params_check.txt" 2>&1 || fail "installed gz.launch.py has no wheel_shape"
fi
CODE=$(git -C "$HERE" rev-parse HEAD 2>/dev/null || echo unknown)
BUILT=$(cat "$CA_INSTALL/.built_head" 2>/dev/null || echo unknown)
t0=$(date +%s)
{
  # h4_judge.guard_stops가 "] start <ISO>"를, team_dev_sync g4_judge가 "domain=<d> "를 읽는다
  echo "[${NUM}_on] start $(date -Is) full build=$CA_INSTALL built_head=$BUILT domain=$DOMAIN partition=$GZ_PARTITION kit=$CODE scene=${SCENE:-none}"
  echo "launch: ${LAUNCH[*]}"
  cat "$OUT/params_check.txt"
} >> "$OUT/run_meta.txt"
env | grep -E '^(ROS_|GZ_|RMW_|GALLIUM)' | sort > "$OUT/env.txt"
cd "$OUT" || fail "cd $OUT"
if [ "$SCENE" = s2 ]; then
  # 카트는 첫 pode3 CLEAN_LAP_START 뒤 청소 로봇이 0.25 m 밖일 때 놓는다. launch와 함께 띄운다(창 1 12-13)
  setsid python3 "$HERE/ca_mover.py" --run "${SCENE}_${NUM}" --out "$OUT" --hold > "$OUT/ca_mover.log" 2>&1 7>&- 8>&- &
  wpid=$!
  echo "mover $wpid" >> "$OUT/pids.txt"
fi
setsid "${LAUNCH[@]}" > "$OUT/launch.log" 2>&1 7>&- 8>&- &
lpid=$!
# shellcheck disable=SC2086
setsid ros2 bag record -o "$OUT/bag" -s mcap $TOPICS > "$OUT/bag.log" 2>&1 7>&- 8>&- &
bpid=$!
printf 'bag %s\nlaunch %s\n' "$bpid" "$lpid" >> "$OUT/pids.txt"
setsid python3 "$HERE/ca_amcl_params.py" --out "$OUT" > "$OUT/amcl_params.log" 2>&1 7>&- 8>&- &
apid=$!
# 운반 로봇의 AMCL도 실물 값인지(Codex 12-13: pode3만 보면 운반 로봇 설정 오류를 놓친다)
amcl_more=""
for r in pode1 pode2; do
  mkdir -p "$OUT/amcl_$r"
  setsid python3 "$HERE/ca_amcl_params.py" --node "/$r/amcl" --out "$OUT/amcl_$r" > "$OUT/amcl_$r/amcl_params.log" 2>&1 7>&- 8>&- &
  amcl_more="$amcl_more $!"
done
setsid python3 "$HERE/ctl_probe.py" --out "$OUT" --goal "$FH4_GOAL" > "$OUT/ctl_probe.log" 2>&1 7>&- 8>&- &
ppid_probe=$!
printf 'amcl_params %s\nctl_probe %s\n' "$apid" "$ppid_probe" >> "$OUT/pids.txt"
say "[${NUM}_on] started: mover ${wpid:-none} bag $bpid launch $lpid"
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
# 물체를 놓은 판은 mover를 먼저 끈다(stop_all 차례: mover → launch → bag). mover는 끝 기록을 쓰고 카트를 치운다
stop_all "$OUT"
for pid in "$apid" "$ppid_probe" $amcl_more; do
  kill -0 "$pid" 2>/dev/null && { kill "$pid"; echo "[${NUM}_on] reader $pid still running at the end: stopped" >> "$OUT/run_meta.txt"; }
done
echo "[${NUM}_on] amcl $(head -c 700 "$OUT/amcl_params.json" 2>/dev/null || echo 'not read')" >> "$OUT/run_meta.txt"
echo "[${NUM}_on] ctl $(python3 "$HERE/ctl_probe.py" --status "$OUT/ctl_probe.json" 2>/dev/null)" >> "$OUT/run_meta.txt"
for fn in summary.json safety.json events.csv fleet_check.json; do
  if [ -s "$OUT/$fn" ]; then echo "[${NUM}_on] file $fn ok"; else echo "[${NUM}_on] file $fn MISSING"; fi
done | tee -a "$OUT/run_meta.txt"
echo "[${NUM}_on] pode_fsm ends: died $(grep -cE 'pode_fsm_node-[0-9]+\]: process has died' "$OUT/launch.log"), finished cleanly $(grep -cE 'pode_fsm_node-[0-9]+\]: process has finished cleanly' "$OUT/launch.log")" >> "$OUT/run_meta.txt"
left=$(leftover_in_domain "$DOMAIN")
[ -n "$left" ] && { echo "[${NUM}_on] left in domain $DOMAIN after stop: $left" >> "$OUT/run_meta.txt"; say "leftover: $left"; }
heavy_unlock
jargs=(run "$OUT" --src "$SRC" --want "$FH4_WANT" --clean-avoid "$FH4_CLEAN_AVOID")
[ -n "$SCENE" ] && jargs+=(--scene "$SCENE")
python3 "$HERE/fh4_judge.py" "${jargs[@]}" --json "$OUT/fh4.json" > "$OUT/fh4.txt" 2> "$OUT/fh4.err"; jrc=$?
say "[${NUM}_on] judge rc=$jrc $(tail -n 1 "$OUT/fh4.txt" | head -c 600)"
exit $jrc
