#!/usr/bin/env bash
# [clean_aisle_defer 사본, 12-13 사용자 16:15 지시] 창 2 kit 커밋 a20c966e7의 b2140/ngc/h4/run_h4.sh(r6pk0 판 실행기)를
# 그대로 옮기고 파라미터 사본만 바꿨다. 바꾼 것(그 밖은 원본 그대로):
#   - AD_MODE=off|on(필수): 판 이름 <번호>_off · <번호>_on. 파라미터 사본은 설치본 fleet_params.yaml에서
#     clean_max_laps 1, dock_front true -> false(실물 설정), clean_aisle_defer false -> true(on만)만 바꾸고,
#     진짜 load_params로 설치본과 다른 키가 정확히 그것뿐인지 본다(원본은 clean_max_laps만 허용).
#   - H4_CLEAN_MAX_LAPS는 1만 받는다(0이면 파라미터 사본이 없어 dock_front를 끌 수 없다).
#   - 판정 h4_judge.py는 판 폴더 이름을 보지 않고 쓰도록 "_on" 대신 AD_MODE 이름으로 판 폴더를 만든다.
# 아래는 원본 머리말이다.
# [b2140 사본] release 트리의 run_h4.sh에서 launch에 cleaner_plan_keep:=false 하나만 더했다(README 0.12, 0.10 사본과 같은 줄)
# H4 장면(청소 비키기 띠를 실제 Nav2 경로로): 운반 pode1 · pode2 + 청소 pode3, gz_v7, sim_dock_stub:=true, cleaners:=pode3,
# cleaner_follow_wall:=false, keeper 기본 켬, headless. 판마다 끝까지(출고 8건 + 첫 CLEAN_LAP_DONE 뒤 20 s, 한도 25분).
# 원본 results/2026-12-02/cleaner_h4/gz/run_h4.sh의 full 모드. 바꾼 것:
#   - H4 켬 판만(판 이름 <번호>_on). 관제 파라미터는 설치본 기본 파일(main 기본값이 clean_band_from_plan: true)이라
#     fleet_params_file 인자를 주지 않는다. 판 앞에 설치본 기본값이 true인지 보고, 아니면 멈춘다
#   - 빌드는 BUILD_DIR(w6_env.sh 뒤 local_setup.bash), 판 폴더 R/h4, 도메인 77(원본 61은 집 PC central 시험 57 ~ 66과 겹침),
#     GZ_PARTITION ngc_h4_<pid>, GALLIUM_DRIVER=d3d12
#   - mkdir 잠금을 뺐다(무거운 작업 잠금은 바깥에서 쥔다). 판 앞 precheck(도메인 비었나) · gz_guard_pre, 판 뒤 gz_guard_post를 더했다
#   - 무효 판(h4_judge.py --check: fleet_record 없음 · MEMSTOP · RTF < 0.9 또는 없음)은 같은 번호로 두 번까지 다시
#     (원본에는 무효 규칙이 없다. 다시 도는 쪽으로만 더했다)
#   - (12-11 19시 사용자 지시, 실행기만 고침 · 기준 그대로) 판을 끝내는 방법: 원본은 출고 8건 + 첫 CLEAN_LAP_DONE 뒤 20 s가 되면
#     launch 프로세스 묶음 전체에 SIGINT를 보냈다. 그러면 노드가 launch의 SIGINT와 겹쳐 두 번 받고 pode_fsm이 -2로 끝났으며,
#     scenario_monitor가 시나리오 끝에 쓰는 summary.json · safety.json · events.csv가 남지 않았다(12-11 새벽 3_on).
#     이제 (1) 그 조건이 차도 scenario_monitor가 summary.json을 쓸 때까지 120 s 더 기다린다. 쓰면 launch는 스스로 끝난다
#     (scenario_monitor on_exit=Shutdown). (2) 끊어야 하면(요약 없음 · 한도 25분 · MEMSTOP) ros2 launch 프로세스에만 SIGINT를
#     보내 launch가 자식을 차례로 끄게 하고, 60 s 안에 안 끝날 때만 묶음 전체를 끈다(run_meta.txt에 적음).
#     (3) 원본의 `timeout 25m`은 신호를 자기 프로세스 묶음 전체에 보내므로 빼고, 같은 한도를 이 셸이 잰다.
#     (4) 판 끝에 결과 파일이 있는지와 pode_fsm 끝 줄 수를 run_meta.txt에 적는다(기록만, 판정은 그대로).
#   - bag 토픽에 pode3 plan · global costmap, 세 로봇 local costmap을 더했다(진열대 틈 분석용, 판정에 안 씀)
#   - (12-12 사용자 지시 B, 실행기만 고침 · 판정 기준 그대로)
#     (1) 청소 바퀴 수 H4_CLEAN_MAX_LAPS(기본 1): 설치본 fleet_params.yaml에서 clean_max_laps만 바꾼 사본을 판 폴더에 만들어
#         fleet_params_file로 준다. 청소 로봇이 첫 바퀴를 마치면 집 P-1에 서서(CLEAN_LAPS_END) 다음 바퀴를 시작하지 않으므로
#         scenario_monitor가 모든 로봇의 주차 IDLE을 보고 판을 스스로 끝낸다. 12-12 팀 dev H4 3판째는 청소 로봇이 집에서
#         IDLE을 보고하기 전에 둘째 바퀴로 떠나 장면이 끝나지 않았다(summary.json 없음 → 도크 판정 불가). 0이면 예전 그대로
#         (fleet_params_file 인자 없음, 끝없이 돎).
#     (2) 칸 가드 감시자가 판 중에 판을 멈추면(guard 폴더 memstop_* 표지가 늘면) run_meta.txt에 MEMSTOP 줄을 적어
#         h4_judge.py --check가 무효로 친다(전에는 실행기 자신의 메모리 멈춤만 적었다). h4_judge.py도 guard.log를 직접 본다.
# 판 끝 조건(출고 8건 + 첫 CLEAN_LAP_DONE 뒤 20 s) · 메모리 1500 MB 멈춤은 원본 그대로다. 판정은 h4_judge.py(기준 문서 2절, H4 켬 기준).
# 사용(WSL, 무거운 작업 잠금 안): HEAVY_LOCK_HELD=1 BUILD_DIR=... [R=...] bash run_h4.sh [N=3] [첫 번호=1]
# 끝 코드: 0 N판 모두 돌고 판정함, 3 무효 세 번인 판이 있음, 1 설정 · precheck · 가드 멈춤
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
# shellcheck disable=SC1091
. "$HERE/../common.sh"
N=${1:-3}; FIRST=${2:-1}
DOMAIN=${H4_DOMAIN:-77}  # 두 칸에서 다른 창이 같은 도구를 쓸 때 H4_DOMAIN으로 바꾼다(70 ~ 99)
LIMIT_S=1500  # 원본 timeout 25m
SUMMARY_WAIT_S=120
OUT=$R/h4
LOG=$OUT/run_h4.log
heavy_check || exit 1
need_build || exit 1
mkdir -p "$OUT"
guard_on
lpid=""; bpid=""
stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
# 판을 끊을 때: ros2 launch 프로세스에만 SIGINT. launch가 자식마다 SIGINT(5 s 뒤 SIGTERM, 다시 5 s 뒤 SIGKILL)를 보낸다.
# 60 s 안에 launch가 안 끝나면 묶음 전체를 끈다. $1 = 판 폴더(기록용)
stop_launch() {
  [ -n "$lpid" ] || return 0
  kill -INT "$lpid" 2>/dev/null
  for _ in $(seq 1 60); do kill -0 "$lpid" 2>/dev/null || return 0; sleep 1; done
  echo "[$(basename "$1")] launch still alive 60 s after SIGINT: stopping the whole group" | tee -a "$1/run_meta.txt"
  stop_group "$lpid"
}
# 실행기가 신호를 받아 끝날 때도 launch에만 먼저 SIGINT(stop_launch). 묶음 전체는 launch가 60 s 안에 안 끝날 때만 끈다
trap 'stop_group "$bpid"; [ -n "$lpid" ] && kill -0 "$lpid" 2>/dev/null && stop_launch "${out:-$R}"; gz_guard_post > /dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
ros_env "$DOMAIN" "ngc_h4_$$" || exit 1
band=$(python3 -c "import fleet_core.common.params as p; print(p.load_params().clean_band_from_plan)" 2>&1)
[ "$band" = True ] || { say "installed default clean_band_from_plan is not True ($band): stop"; exit 1; }
H4_CLEAN_MAX_LAPS=${H4_CLEAN_MAX_LAPS:-1}
[ "$H4_CLEAN_MAX_LAPS" = 1 ] || { say "this copy takes H4_CLEAN_MAX_LAPS=1 only (got '$H4_CLEAN_MAX_LAPS')"; exit 1; }
case ${AD_MODE:-} in
  off) AD_DEFER=false ;;
  on) AD_DEFER=true ;;
  *) say "AD_MODE must be off or on (got '${AD_MODE:-}')"; exit 1 ;;
esac
PARAMS_SRC=$(python3 -c "import fleet_core.common.params as p; print(p.DEFAULT_PARAMS)") \
  || { say "cannot find the installed fleet_params.yaml"; exit 1; }
make_params() {  # $1 = 판 폴더. clean_max_laps · dock_front · clean_aisle_defer만 바꾸고, 진짜 load_params로 그것뿐인지 본다
  local p=$1/h4_fleet_params.yaml
  sed -E -e "s/^clean_max_laps: 0( |\$)/clean_max_laps: $H4_CLEAN_MAX_LAPS\1/" \
      -e "s/^dock_front: true( |\$)/dock_front: false\1/" \
      -e "s/^clean_aisle_defer: false( |\$)/clean_aisle_defer: $AD_DEFER\1/" "$PARAMS_SRC" > "$p" || return 1
  python3 - "$PARAMS_SRC" "$p" "$H4_CLEAN_MAX_LAPS" "$AD_DEFER" <<'PY'
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
a, b = asdict(load_params(sys.argv[1])), asdict(load_params(sys.argv[2]))
diff = {k: (a[k], b[k]) for k in a if a[k] != b[k]}
want = {"clean_max_laps": (0, int(sys.argv[3])), "dock_front": (True, False)}
if sys.argv[4] == "true":
    want["clean_aisle_defer"] = (False, True)
# assert가 아니라 끝 코드로 멈춘다(PYTHONOPTIMIZE에서도 검사가 빠지지 않게)
if diff != want:
    sys.exit(f"params copy differs from the installed default other than {want}: {diff}")
if a["clean_aisle_defer"] is not False:
    sys.exit("installed default clean_aisle_defer is not False")
if b["clean_band_from_plan"] is not True:
    sys.exit(f"params copy has clean_band_from_plan {b['clean_band_from_plan']}")
print("params diff", dict(sorted(diff.items())))
PY
}

one() {  # $1 = 판 폴더. 0 판이 끝남, 5 precheck, 75 가드
  local out=$1 t0 avail f now ships lap done_at sum_at rc fn ms0 ms1 pargs=()
  rm -rf "$out"; mkdir -p "$out"
  cd "$out" || return 1
  if [ "$H4_CLEAN_MAX_LAPS" != 0 ]; then
    make_params "$out" > "$out/params_check.txt" 2>&1 || { say "params copy check failed: $(tail -n 2 "$out/params_check.txt")"; return 1; }
    pargs=(fleet_params_file:="$out/h4_fleet_params.yaml")
  fi
  precheck "$DOMAIN" > "$out/precheck.txt" 2>&1 || { say "precheck failed: $(tail -n 1 "$out/precheck.txt")"; return 5; }
  gz_guard_pre || { say "guard pre failed rc=$?"; return 75; }
  ms0=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' 2>/dev/null | wc -l)
  t0=$(date +%s)
  echo "[$(basename "$out")] start $(date -Is) full build=$BUILD_DIR domain=$DOMAIN partition=$GZ_PARTITION" | tee "$out/run_meta.txt"
  python3 -c "import fleet_core, fleet_core.common.params as p; print('fleet_core', fleet_core.__file__, 'clean_band_from_plan', p.load_params().clean_band_from_plan)" \
      | tee -a "$out/run_meta.txt"
  echo "[$(basename "$out")] H4_CLEAN_MAX_LAPS=$H4_CLEAN_MAX_LAPS ${pargs[*]}" | tee -a "$out/run_meta.txt"
  [ -e "$out/params_check.txt" ] && cat "$out/params_check.txt" >> "$out/run_meta.txt"
  setsid ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      cleaner_follow_wall:=false cleaner_plan_keep:=false "${pargs[@]}" result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state \
      /pode1/move_plan /pode2/move_plan /pode3/move_plan \
      /pode1/plan_kept /pode2/plan_kept /pode3/plan_kept /pode1/plan /pode2/plan /pode3/plan \
      /pode1/global_costmap/costmap /pode2/global_costmap/costmap /pode3/global_costmap/costmap \
      /pode1/global_costmap/costmap_updates /pode2/global_costmap/costmap_updates /pode3/global_costmap/costmap_updates \
      /pode1/local_costmap/costmap /pode2/local_costmap/costmap /pode3/local_costmap/costmap \
      /pode1/scan /pode2/scan /pode3/scan /tf /tf_static \
      /pode1/tf /pode2/tf /pode3/tf /pode1/tf_static /pode2/tf_static /pode3/tf_static \
      /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth \
      /pode1/amcl_pose /pode2/amcl_pose /pode3/amcl_pose \
      /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel > "$out/bag.log" 2>&1 &
  bpid=$!
  echo "# t_s mem_available_mb" > "$out/mem.txt"
  done_at=; sum_at=
  while kill -0 $lpid 2>/dev/null; do
    now=$(date +%s)
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    echo "$(( now - t0 )) $avail" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$(basename "$out")] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"
      stop_launch "$out"; break
    fi
    if [ $(( now - t0 )) -ge "$LIMIT_S" ]; then
      echo "[$(basename "$out")] stop at the ${LIMIT_S} s limit" | tee -a "$out/run_meta.txt"
      stop_launch "$out"; break
    fi
    if [ -e "$out/summary.json" ]; then
      # scenario_monitor가 시나리오를 끝내고 결과를 썼다. launch는 스스로 끝난다(on_exit=Shutdown). 30 s 안에 안 끝나면 끊는다
      [ -n "$sum_at" ] || { sum_at=$now; echo "[$(basename "$out")] scenario finished (summary.json) at $(( now - t0 ))s" | tee -a "$out/run_meta.txt"; }
      if [ $(( now - sum_at )) -ge 30 ]; then
        echo "[$(basename "$out")] stop: launch still running 30 s after summary.json" | tee -a "$out/run_meta.txt"
        stop_launch "$out"; break
      fi
    fi
    f=$out/fleet_record.jsonl
    if [ -z "$sum_at" ] && [ -e "$f" ]; then
      ships=$(grep -c '"status": "SHIPPED"' "$f"); lap=$(grep -c '"code": "CLEAN_LAP_DONE"' "$f")
      if [ "$ships" -ge 8 ] && [ "$lap" -ge 1 ]; then
        [ -n "$done_at" ] || done_at=$now
        if [ $(( now - done_at )) -ge $(( 20 + SUMMARY_WAIT_S )) ]; then
          echo "[$(basename "$out")] stop: ships $ships, laps $lap, no summary.json $(( 20 + SUMMARY_WAIT_S )) s after" | tee -a "$out/run_meta.txt"
          stop_launch "$out"; break
        fi
      fi
    fi
    sleep 2
  done
  wait $lpid; rc=$?
  echo "[$(basename "$out")] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  ms1=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' 2>/dev/null | wc -l)
  [ "$ms1" -gt "$ms0" ] && echo "[$(basename "$out")] MEMSTOP by the guard watcher (memstop files $ms0 -> $ms1)" | tee -a "$out/run_meta.txt"
  kill -0 -- "-$lpid" 2>/dev/null && echo "[$(basename "$out")] processes left in the launch group after launch ended: stopping them" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
  for fn in summary.json safety.json events.csv fleet_check.json; do
    if [ -s "$out/$fn" ]; then echo "[$(basename "$out")] file $fn ok"; else echo "[$(basename "$out")] file $fn MISSING"; fi
  done | tee -a "$out/run_meta.txt"
  echo "[$(basename "$out")] pode_fsm ends: died $(grep -cE 'pode_fsm_node-[0-9]+\]: process has died' "$out/launch.log"), finished cleanly $(grep -cE 'pode_fsm_node-[0-9]+\]: process has finished cleanly' "$out/launch.log")" | tee -a "$out/run_meta.txt"
  lpid=""; bpid=""
  sleep 5
  gz_guard_post >> "$out/run_meta.txt" 2>&1 || echo "guard post failed" >> "$out/run_meta.txt"
  cd "$OUT" || return 1
  [ -e "$GZ_GUARD_DIR/STOP" ] && return 75
  return 0
}

status=0
say "h4 start: N=$N first=$FIRST build=$BUILD_DIR domain=$DOMAIN partition=$GZ_PARTITION chain=$GZ_CHAIN"
for i in $(seq "$FIRST" $((FIRST + N - 1))); do
  RUN=$OUT/${i}_$AD_MODE
  [ -e "$RUN/DONE" ] && { say "${i}_$AD_MODE done before, skip"; continue; }
  if [ -e "$RUN" ]; then
    move_aside "$RUN" aborted || { say "cannot move ${i}_$AD_MODE aside: stop"; exit 1; }
    say "${i}_$AD_MODE unfinished folder moved aside"
  fi
  for try in 1 2 3; do
    say "${i}_$AD_MODE try $try start"
    one "$RUN"; rc=$?
    [ $rc = 0 ] || { say "${i}_$AD_MODE stopped (rc=$rc: 5 precheck, 75 guard)"; exit 1; }
    check=$(python3 "$HERE/h4_judge.py" --check "$RUN" 2>"$RUN/check.err"); crc=$?
    say "${i}_$AD_MODE try $try check rc=$crc $check"
    if [ $crc = 0 ]; then date -Is > "$RUN/DONE"; break; fi
    # 다음 시도의 one()이 판 폴더를 지우므로 옮기기에 실패하면 멈춘다
    move_aside "$RUN" "invalid_$try" || { say "cannot move ${i}_$AD_MODE aside: stop"; exit 1; }
    [ "$try" = 3 ] && { say "${i}_$AD_MODE invalid 3 times: undetermined"; status=3; }
  done
done
# 끝난 판을 모두 판정(판마다 JSON 한 줄 + 기준 2절 종합 한 줄)
mapfile -t dirs < <(for d in "$OUT"/*_"$AD_MODE"; do [ -e "$d/DONE" ] && echo "$d"; done)
rm -f "$OUT/judge.jsonl"  # 앞 실행의 판정이 남아 이번 판정으로 읽히지 않게
if [ ${#dirs[@]} -gt 0 ]; then
  python3 "$HERE/h4_judge.py" "${dirs[@]}" --json "$OUT/judge.jsonl" > "$OUT/judge.txt" 2> "$OUT/judge.err"
  jrc=$?
  say "h4 judged ${#dirs[@]} runs rc=$jrc -> $OUT/judge.txt"
  # 0 합격 · 4 불합격 · 3 판정 못 함. 그 밖(예외)은 판정 못 함으로 끝낸다. 끝 코드는 더 나쁜 쪽(4 > 3 > 0)
  case $jrc in
    0) ;;
    4) status=4 ;;
    3) [ "$status" = 4 ] || status=3 ;;
    *) say "h4 judge error rc=$jrc (see judge.err)"; [ "$status" = 4 ] || status=3 ;;
  esac
else
  say "h4: no finished run to judge"; [ "$status" = 4 ] || status=3
fi
say "h4 end status=$status"
exit $status
