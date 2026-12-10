#!/usr/bin/env bash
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
# bag 토픽 · 판 끝 규칙 · 메모리 1500 MB 멈춤은 원본 그대로다. 판정은 h4_judge.py(기준 문서 2절, H4 켬 기준).
# 사용(WSL, 무거운 작업 잠금 안): HEAVY_LOCK_HELD=1 BUILD_DIR=... [R=...] bash run_h4.sh [N=3] [첫 번호=1]
# 끝 코드: 0 N판 모두 돌고 판정함, 3 무효 세 번인 판이 있음, 1 설정 · precheck · 가드 멈춤
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
# shellcheck disable=SC1091
. "$HERE/../common.sh"
N=${1:-3}; FIRST=${2:-1}
DOMAIN=77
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
trap 'stop_group "$bpid"; stop_group "$lpid"; gz_guard_post > /dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
ros_env "$DOMAIN" "ngc_h4_$$" || exit 1
band=$(python3 -c "import fleet_core.common.params as p; print(p.load_params().clean_band_from_plan)" 2>&1)
[ "$band" = True ] || { say "installed default clean_band_from_plan is not True ($band): stop"; exit 1; }

one() {  # $1 = 판 폴더. 0 판이 끝남, 5 precheck, 75 가드
  local out=$1 t0 avail f now ships lap done_at rc
  rm -rf "$out"; mkdir -p "$out"
  cd "$out" || return 1
  precheck "$DOMAIN" > "$out/precheck.txt" 2>&1 || { say "precheck failed: $(tail -n 1 "$out/precheck.txt")"; return 5; }
  gz_guard_pre || { say "guard pre failed rc=$?"; return 75; }
  t0=$(date +%s)
  echo "[$(basename "$out")] start $(date -Is) full build=$BUILD_DIR domain=$DOMAIN partition=$GZ_PARTITION" | tee "$out/run_meta.txt"
  python3 -c "import fleet_core, fleet_core.common.params as p; print('fleet_core', fleet_core.__file__, 'clean_band_from_plan', p.load_params().clean_band_from_plan)" \
      | tee -a "$out/run_meta.txt"
  setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      cleaner_follow_wall:=false result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state \
      /pode1/move_plan /pode2/move_plan /pode3/move_plan \
      /pode1/plan_kept /pode2/plan_kept /pode1/plan /pode2/plan \
      /pode1/global_costmap/costmap /pode2/global_costmap/costmap \
      /pode1/global_costmap/costmap_updates /pode2/global_costmap/costmap_updates \
      /pode1/scan /pode2/scan /pode3/scan /tf /tf_static \
      /pode1/tf /pode2/tf /pode3/tf /pode1/tf_static /pode2/tf_static /pode3/tf_static \
      /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth \
      /pode1/amcl_pose /pode2/amcl_pose /pode3/amcl_pose \
      /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel > "$out/bag.log" 2>&1 &
  bpid=$!
  echo "# t_s mem_available_mb" > "$out/mem.txt"
  done_at=
  while kill -0 $lpid 2>/dev/null; do
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    echo "$(( $(date +%s) - t0 )) $avail" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$(basename "$out")] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"
      stop_group $lpid; break
    fi
    f=$out/fleet_record.jsonl
    if [ -e "$f" ]; then
      ships=$(grep -c '"status": "SHIPPED"' "$f"); lap=$(grep -c '"code": "CLEAN_LAP_DONE"' "$f")
      if [ "$ships" -ge 8 ] && [ "$lap" -ge 1 ]; then
        [ -z "$done_at" ] && done_at=$(date +%s)
        if [ $(( $(date +%s) - done_at )) -ge 20 ]; then
          echo "[$(basename "$out")] stop: ships $ships, laps $lap" | tee -a "$out/run_meta.txt"
          stop_group $lpid; break
        fi
      fi
    fi
    sleep 2
  done
  wait $lpid; rc=$?
  echo "[$(basename "$out")] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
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
  RUN=$OUT/${i}_on
  [ -e "$RUN/DONE" ] && { say "${i}_on done before, skip"; continue; }
  if [ -e "$RUN" ]; then
    move_aside "$RUN" aborted || { say "cannot move ${i}_on aside: stop"; exit 1; }
    say "${i}_on unfinished folder moved aside"
  fi
  for try in 1 2 3; do
    say "${i}_on try $try start"
    one "$RUN"; rc=$?
    [ $rc = 0 ] || { say "${i}_on stopped (rc=$rc: 5 precheck, 75 guard)"; exit 1; }
    check=$(python3 "$HERE/h4_judge.py" --check "$RUN" 2>"$RUN/check.err"); crc=$?
    say "${i}_on try $try check rc=$crc $check"
    if [ $crc = 0 ]; then date -Is > "$RUN/DONE"; break; fi
    # 다음 시도의 one()이 판 폴더를 지우므로 옮기기에 실패하면 멈춘다
    move_aside "$RUN" "invalid_$try" || { say "cannot move ${i}_on aside: stop"; exit 1; }
    [ "$try" = 3 ] && { say "${i}_on invalid 3 times: undetermined"; status=3; }
  done
done
# 끝난 판을 모두 판정(판마다 JSON 한 줄 + 기준 2절 종합 한 줄)
mapfile -t dirs < <(for d in "$OUT"/*_on; do [ -e "$d/DONE" ] && echo "$d"; done)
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
