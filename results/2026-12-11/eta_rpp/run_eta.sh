#!/usr/bin/env bash
# RPP ETA 프로필 값 맞추기 Gazebo 판(2026-12-11, 집 PC WSL). 기준은 같은 폴더의 criteria.md.
# 장면: H4 장면(12-02 ETA 측정 · 12-11 좁은 틈 회귀와 같음) = gz_v7, 운반 pode1 · pode2 + 청소 pode3, sim_dock_stub:=true,
#       cleaner_follow_wall:=false, headless, 관제 파라미터는 설치본 기본 파일(eta_profile 없음 = rpp, eta_from_plan 켬).
# 판 하나 = 출고 8건 + 첫 CLEAN_LAP_DONE 뒤 20 s(한도 25분). 판을 끝내는 방법은
# results/2026-12-11/narrow_gap_costmap/scripts/h4/run_h4.sh(044f5cace)의 one()을 그대로 옮겼다. 바꾼 것:
#   - 도메인 ETA_DOMAIN(기본 88), GZ_PARTITION etarpp_<pid>, 판 폴더 R/runs/<번호>
#   - bag 토픽은 ETA 분석 · 참 자세 확인에 필요한 것만(costmap · scan을 뺐다. 판정에 안 씀)
#   - 판 앞에 설치본 기본 파라미터가 rpp 프로필(1.0 / 1.0 / 0.05) · eta_from_plan 켬 · clean_band_from_plan 켬인지 본다
#   - 무효 판(h4_judge.py --check: fleet_record 없음 · MEMSTOP(감시자 표지 포함) · RTF < 0.9 또는 없음, 그리고 이 소스로
#     재생한 결과가 기록과 다름)은 같은 번호로 다시 돈다. 같은 까닭의 무효가 두 번이면(앞 실행에서 옮겨 둔 무효 판 포함) 멈춘다
#     (criteria.md 6절 "같은 실패 두 번이면 멈추고 보고")
#   - N판이 끝나면 eta_rpp.py로 분석해 R/analysis/table.md · result.json을 쓴다
# 사용(WSL, 무거운 작업 잠금 두 칸 가운데 빈 칸):
#   flock -n ~/ros2camp/.heavy_run.lock2 env HEAVY_LOCK=$HOME/ros2camp/.heavy_run.lock2 HEAVY_LOCK_HELD=1 \
#     BUILD_DIR=<install> R=~/gz_runs/etarpp [CODE=<빌드한 커밋>] bash run_eta.sh [N=3]
# 이미 DONE이 있는 번호는 건너뛴다(N을 늘려 다시 부르면 이어서 돈다).
# 끝 코드: 0 판 · 분석 끝, 1 설정 · 잠금 · precheck · 가드 멈춤, 3 같은 무효 두 번(멈춤) · 분석 못 함
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
NGC=$HERE/../narrow_gap_costmap/scripts
R=${R:-$HOME/gz_runs/etarpp}
# shellcheck disable=SC1091
. "$NGC/common.sh"
N=${1:-3}
DOMAIN=${ETA_DOMAIN:-88}
LIMIT_S=1500
SUMMARY_WAIT_S=120
OUT=$R/runs
LOG=$R/run_eta.log
heavy_check || exit 1
need_build || exit 1
mkdir -p "$OUT"
export GZ_CHAIN=${GZ_CHAIN:-etarpp_$$}
guard_on
lpid=""; bpid=""
stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
stop_launch() {  # ros2 launch에만 SIGINT, 60 s 안에 안 끝나면 묶음 전체. $1 = 판 폴더
  [ -n "$lpid" ] || return 0
  kill -INT "$lpid" 2>/dev/null
  for _ in $(seq 1 60); do kill -0 "$lpid" 2>/dev/null || return 0; sleep 1; done
  echo "[$(basename "$1")] launch still alive 60 s after SIGINT: stopping the whole group" | tee -a "$1/run_meta.txt"
  stop_group "$lpid"
}
# 실행기가 신호를 받아 끝날 때도 launch에만 먼저 SIGINT(stop_launch). 묶음 전체는 launch가 60 s 안에 안 끝날 때만 끈다
# (run_h4.sh 0b81cab90과 같음. 묶음 전체에 SIGINT를 보내면 pode_fsm이 두 번 받아 -2로 끝났다)
trap 'stop_group "$bpid"; [ -n "$lpid" ] && kill -0 "$lpid" 2>/dev/null && stop_launch "${out:-$R}"; gz_guard_post > /dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
ros_env "$DOMAIN" "etarpp_$$" || exit 1
prof=$(python3 -c "import fleet_core.common.params as p; q=p.load_params(); print(q.nav_eta_speed_ratio, q.nav_turn_rps, q.nav_goal_tolerance_m, q.eta_from_plan, q.clean_band_from_plan)" 2>&1)
[ "$prof" = "1.0 1.0 0.05 True True" ] \
  || { say "installed defaults are not 'ratio turn tol eta_from_plan clean_band = 1.0 1.0 0.05 True True' ($prof): stop"; exit 1; }

one() {  # $1 = 판 폴더. 0 판이 끝남, 5 precheck, 75 가드
  local out=$1 t0 avail f now ships lap done_at sum_at rc fn
  rm -rf "$out"; mkdir -p "$out"
  cd "$out" || return 1
  # lap/precheck.sh는 ros2 topic list가 실패하면(시간 초과 포함) 6으로 끝나 판을 멈춘다(run_g4.sh 468d3ea9e와 같은 뜻)
  precheck "$DOMAIN" > "$out/precheck.txt" 2>&1 || { say "precheck failed: $(tail -n 1 "$out/precheck.txt")"; return 5; }
  gz_guard_pre || { say "guard pre failed rc=$?"; return 75; }
  t0=$(date +%s)
  echo "[$(basename "$out")] start $(date -Is) build=$BUILD_DIR code=${CODE:-?} domain=$DOMAIN partition=$GZ_PARTITION profile=$prof" | tee "$out/run_meta.txt"
  setsid ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      cleaner_follow_wall:=false result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state \
      /pode1/move_plan /pode2/move_plan /pode3/move_plan /pode1/plan /pode2/plan /pode3/plan \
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
  stop_group $bpid
  stop_group $lpid
  lpid=""; bpid=""
  sleep 5
  gz_guard_post >> "$out/run_meta.txt" 2>&1 || echo "guard post failed" >> "$out/run_meta.txt"
  # 판 중 메모리 감시자(gz_guard.sh)가 판을 끊었으면 memstop_* 표지만 남는다: run_meta에 MEMSTOP을 적어 무효로 만든다
  if [ -n "$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' -newer "$out/precheck.txt" 2>/dev/null)" ]; then
    echo "[$(basename "$out")] MEMSTOP by the guard watcher" | tee -a "$out/run_meta.txt"
  fi
  cd "$OUT" || return 1
  [ -e "$GZ_GUARD_DIR/STOP" ] && return 75
  return 0
}

REPO=$(cd "$HERE/../../.." && pwd)
declare -A seen  # 무효 까닭(첫 낱말) -> 횟수. 앞 실행에서 옮겨 둔 무효 판(invalid_reasons.txt)도 센다
for f in "$OUT"/*.invalid_*/invalid_reasons.txt; do
  [ -e "$f" ] || continue
  for w in $(cat "$f"); do seen[$w]=$(( ${seen[$w]:-0} + 1 )); done
done
for w in "${!seen[@]}"; do  # 앞 실행이 같은 까닭 두 번으로 멈췄으면 다시 부르기만으로 풀리지 않는다
  [ "${seen[$w]}" -ge 2 ] && { say "same invalid reason twice before ($w, see $OUT/*.invalid_*): stop and report"; exit 3; }
done
say "etarpp start: N=$N build=$BUILD_DIR code=${CODE:-?} domain=$DOMAIN partition=$GZ_PARTITION chain=$GZ_CHAIN profile=$prof"
for i in $(seq 1 "$N"); do
  RUN=$OUT/$i
  [ -e "$RUN/DONE" ] && { say "run $i done before, skip"; continue; }
  if [ -e "$RUN" ]; then
    move_aside "$RUN" aborted || { say "cannot move run $i aside: stop"; exit 1; }
  fi
  while :; do
    one "$RUN"; rc=$?
    [ $rc = 0 ] || { say "run $i stopped (rc=$rc: 5 precheck, 75 guard)"; exit 1; }
    check=$(python3 "$NGC/h4/h4_judge.py" --check "$RUN" 2>"$RUN/check.err"); crc=$?
    say "run $i check rc=$crc $check"
    if [ $crc = 0 ]; then
      # 분석은 이 소스로 재생한다: 기록과 같아야 쓸 수 있다(criteria.md 6절)
      python3 "$REPO/tools/replay.py" "$RUN/fleet_record.jsonl" > "$RUN/replay.txt" 2>&1; prc=$?
      say "run $i replay rc=$prc $(tail -n 1 "$RUN/replay.txt")"
      # 끝 줄이 정확히 "same as recorded"여야 한다(비교 못 함 · 잘린 끝 줄 · 비교 못 한 뒷줄도 rc 0이라 rc만 보지 않는다)
      if [ $prc = 0 ] && [ "$(tail -n 1 "$RUN/replay.txt")" = "same as recorded" ]; then date -Is > "$RUN/DONE"; break; fi
      reasons=replay
    else
      # 까닭마다 첫 낱말로 센다(no(fleet_record) / MEMSTOP / real-time). 판정 도구가 실패하면 그 자체를 까닭으로 센다
      reasons=$(python3 -c "import json,sys; print(' '.join(sorted({w.split()[0] for w in json.loads(sys.argv[1])['invalid']})))" "$check" 2>/dev/null)
      [ -n "$reasons" ] || reasons=check_error
    fi
    echo "$reasons" > "$RUN/invalid_reasons.txt"
    move_aside "$RUN" invalid || { say "cannot move run $i aside: stop"; exit 1; }
    for w in $reasons; do
      seen[$w]=$(( ${seen[$w]:-0} + 1 ))
      if [ "${seen[$w]}" -ge 2 ]; then say "same invalid reason twice ($w): stop and report"; exit 3; fi
    done
  done
done

mkdir -p "$R/analysis"
args=()
for i in $(seq 1 "$N"); do [ -e "$OUT/$i/DONE" ] && args+=(--run "$i=$OUT/$i"); done  # 1 ~ N번만
nice -n 19 python3 "$HERE/eta_rpp.py" --code "$REPO" "${args[@]}" --scan \
  --label "calibration runs $R (build ${CODE:-$BUILD_DIR})" --json "$R/analysis/result.json" \
  > "$R/analysis/table.md" 2> "$R/analysis/analysis.err"
arc=$?
say "etarpp analysis rc=$arc -> $R/analysis/table.md: $(grep -m1 '판정' "$R/analysis/table.md")"
[ $arc = 0 ] || exit 3
exit 0
