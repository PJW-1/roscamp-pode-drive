#!/usr/bin/env bash
# run_tuck_b.sh: 사용자 12-12 11:45 지시 B(붙어 서기 장면 5판, 잠금 순서 1번)의 실행기.
# analysis/clean-tuck-2026-12-11 918a97ac8의 run_tuck.sh를 복사해 아래만 바꿨다(판 전 기준은 ../README.md 1절):
#   - 도구(common.sh · h4_judge.py · tuck_check.py · clean_tuck_spins.py)는 worktree wt/h4gap-1211(918a97ac8, 깨끗함)의 것을 그대로 쓴다
#   - 결과 뿌리 기본 R=~/gz_runs/tuck1212, 판 폴더 R/tuck/<n>_tuck
#   - launch에 fleet_params_file:=R/fleet_params_laps1.yaml(설치본 fleet_params.yaml에서 clean_max_laps만 0 -> 1, 월요일 시연 값)을 준다.
#     그래야 청소 로봇이 한 바퀴 뒤 집에 서고(CLEAN_LAPS_END) 시나리오가 끝난다. 다른 값은 설치본 그대로다
#   - 분석: clean_tuck_spins.py(기록)에 더해 tuck_judge.py(B 판정)로 판 폴더에 tuck_b.json을 남긴다. 둘 다 성공해야 DONE
#   - 끝에 tuck_judge.py --table로 R/tuck/tuck_b_table.md와 종합 판정을 낸다
# 사용(WSL): HEAVY_SLOT_ONLY=1 ~/ros2camp/heavy_slot.sh env HEAVY_LOCK_HELD=1 BUILD_DIR=~/gg_build/tuck1212/install bash run_tuck_b.sh 5 1
#        bash run_tuck_b.sh --dry-run
MY=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
HERE=/mnt/c/Users/pjw/ros2camp/wt/h4gap-1211/results/2026-12-11/narrow_gap_costmap/scripts/clean_tuck
DRY=0
[ "${1:-}" = --dry-run ] && { DRY=1; shift; }
R_GIVEN=${R:-}
R=${R:-$HOME/gz_runs/tuck1212}
PARAMS=$R/fleet_params_laps1.yaml
BJUDGE=$MY/tuck_judge.py
# shellcheck disable=SC1091
. "$HERE/../common.sh"
N=${1:-3}; FIRST=${2:-1}
DOMAIN=89
SLOT1=$HOME/ros2camp/.heavy_run.lock
LIMIT_S=1500
SUMMARY_WAIT_S=120
OUT=$R/tuck
LOG=$OUT/run_tuck.log
SPINS=$HERE/../h4/clean_tuck_spins.py
JUDGE=$HERE/../h4/h4_judge.py
TCHECK=$HERE/tuck_check.py
LAUNCH_ARGS=(layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true
             cleaner_follow_wall:=false fleet_params_file:=$PARAMS)
TOPICS=(/central/events /pode1/state /pode2/state /pode3/state
        /pode1/move_plan /pode2/move_plan /pode3/move_plan
        /pode1/plan_kept /pode2/plan_kept /pode3/plan_kept /pode1/plan /pode2/plan /pode3/plan
        /pode1/global_costmap/costmap /pode2/global_costmap/costmap /pode3/global_costmap/costmap
        /pode1/global_costmap/costmap_updates /pode2/global_costmap/costmap_updates /pode3/global_costmap/costmap_updates
        /pode1/local_costmap/costmap /pode2/local_costmap/costmap /pode3/local_costmap/costmap
        /pode1/scan /pode2/scan /pode3/scan /tf /tf_static
        /pode1/tf /pode2/tf /pode3/tf /pode1/tf_static /pode2/tf_static /pode3/tf_static
        /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth
        /pode1/amcl_pose /pode2/amcl_pose /pode3/amcl_pose
        /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel)

slot_ok() {
  [ "${HEAVY_SLOT_ONLY:-}" = 1 ] || { echo "HEAVY_SLOT_ONLY=1 is not set: this runner takes slot 1 only"; return 1; }
  [ "$(readlink -f "$HEAVY_LOCK")" = "$(readlink -f "$SLOT1")" ] || { echo "HEAVY_LOCK=$HEAVY_LOCK is not slot 1 ($SLOT1)"; return 1; }
}


if [ "$DRY" = 1 ]; then
  bash -n "$0" && echo "syntax ok"
  slot_ok && echo "slot ok: $HEAVY_LOCK" || echo "slot: not held now (needs HEAVY_SLOT_ONLY=1 via heavy_slot.sh at run time)"
  need_build && echo "build ok: $BUILD_DIR" || exit 1
  domain_ok "$DOMAIN" && echo "domain ok: $DOMAIN"
  ros_env "$DOMAIN" "tuck1212_dry_$$" || exit 1
  [ -f "$SPINS" ] && [ -f "$JUDGE" ] && [ -f "$TCHECK" ] && echo "tools ok"
  known=$(ros2 launch fleet_gz_sim gz.launch.py --show-args 2>&1 | sed -n "s/^    '\([a-z_]*\)':.*/\1/p")
  miss=0
  for a in "${LAUNCH_ARGS[@]}" result_dir:=x; do
    name=${a%%:=*}
    if grep -qx "$name" <<< "$known"; then echo "launch arg ok: $a"; else echo "launch arg UNKNOWN: $name"; miss=1; fi
  done
  [ -n "$(ros2 pkg prefix fleet_gz_sim 2>/dev/null)" ] && echo "package fleet_gz_sim: $(ros2 pkg prefix fleet_gz_sim)"
  band=$(python3 -c "import fleet_core.common.params as p; print(p.load_params().clean_band_from_plan)" 2>&1)
  echo "installed clean_band_from_plan: $band"
  echo "would run: ros2 launch fleet_gz_sim gz.launch.py ${LAUNCH_ARGS[*]} result_dir:=$OUT/<n>_tuck"
  echo "would record ${#TOPICS[@]} topics (pode3 local costmap: $(printf '%s\n' "${TOPICS[@]}" | grep -c '^/pode3/local_costmap/costmap$'))"
  exit $miss
fi

stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
stop_launch() {  # run_h4.sh와 같다: launch에만 SIGINT, 60 s 안에 안 끝나면 묶음 전체
  [ -n "$lpid" ] || return 0
  kill -INT "$lpid" 2>/dev/null
  for _ in $(seq 1 60); do kill -0 "$lpid" 2>/dev/null || return 0; sleep 1; done
  echo "[$(basename "$1")] launch still alive 60 s after SIGINT: stopping the whole group" | tee -a "$1/run_meta.txt"
  stop_group "$lpid"
}
band_ok() {
  local band
  band=$(python3 -c "import fleet_core.common.params as p; print(p.load_params().clean_band_from_plan)" 2>&1)
  [ "$band" = True ] || { say "installed default clean_band_from_plan is not True ($band): stop"; return 1; }
}

one() {  # $1 = 판 폴더. 0 판이 끝남, 5 precheck, 75 가드 (run_h4.sh의 one()과 같은 순서)
  local out=$1 t0 avail f now ships lap done_at sum_at rc fn
  rm -rf "$out"; mkdir -p "$out"
  cd "$out" || return 1
  precheck "$DOMAIN" > "$out/precheck.txt" 2>&1 || { say "precheck failed: $(tail -n 1 "$out/precheck.txt")"; return 5; }
  gz_guard_pre || { say "guard pre failed rc=$?"; return 75; }
  t0=$(date +%s)
  echo "[$(basename "$out")] start $(date -Is) tuck build=$BUILD_DIR domain=$DOMAIN partition=$GZ_PARTITION slot=$HEAVY_LOCK" | tee "$out/run_meta.txt"
  setsid ros2 launch fleet_gz_sim gz.launch.py "${LAUNCH_ARGS[@]}" result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap "${TOPICS[@]}" > "$out/bag.log" 2>&1 &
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
  for fn in summary.json safety.json events.csv fleet_check.json; do
    if [ -s "$out/$fn" ]; then echo "[$(basename "$out")] file $fn ok"; else echo "[$(basename "$out")] file $fn MISSING"; fi
  done | tee -a "$out/run_meta.txt"
  lpid=""; bpid=""
  sleep 5
  gz_guard_post >> "$out/run_meta.txt" 2>&1 || echo "guard post failed" >> "$out/run_meta.txt"
  cd "$OUT" || return 1
  [ -e "$GZ_GUARD_DIR/STOP" ] && return 75
  return 0
}

# 판 분석: 성공하면 DONE. 0 성공, 1 실패(판은 VALID로 남아 다음에 분석만 다시)
analyze() {  # $1 = 판 폴더, $2 = 이름
  local scene
  # 옛 · 덜 된 결과를 남기지 않는다: 분석이 실패하면 그 판은 표에도 장면 수에도 들지 않는다(판 전 검토 뒤 고침, 셋째)
  rm -f "$1/DONE" "$1/clean_tuck.json" "$1/scene.txt" || { say "$2 cannot clear the old analysis files"; return 1; }
  if ! nice -n 19 python3 "$SPINS" "$1" --costmap --json "$1/clean_tuck.json" > "$1/clean_tuck.md" 2> "$1/clean_tuck.err"; then
    say "$2 clean_tuck_spins failed (see clean_tuck.err): run kept as VALID, analysis only next time"; return 1
  fi
  if ! nice -n 19 python3 "$BJUDGE" "$1" --json "$1/tuck_b.json" > /dev/null 2> "$1/tuck_b.err"; [ ! -s "$1/tuck_b.json" ]; then
    say "$2 tuck_judge failed (see tuck_b.err): run kept as VALID, analysis only next time"; return 1
  fi
  say "$2 B: $(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(d["verdict"], "tucks", len([w for w in d["tucks"] if w["ok"]]))' "$1/tuck_b.json")"
  scene=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))[0]["scene"])' "$1/clean_tuck.json" 2>/dev/null)
  [ -n "$scene" ] || { say "$2 no scene in clean_tuck.json: run kept as VALID"; return 1; }
  echo "$scene" > "$1/scene.txt" || { say "$2 cannot write scene.txt: run kept as VALID"; return 1; }
  printf '%s\n%s\n%s\n' "$DONE_TAG" "$(date -Is)" "$1/clean_tuck.json" > "$1/DONE" \
    || { say "$2 cannot write DONE: run kept as VALID"; rm -f "$1/DONE"; return 1; }
  say "$2 scene: $scene"
}
worse() { [ "$1" -gt "$status" ] && status=$1; }
# DONE은 이 판(v2)의 분석이 성공했다는 표지다. 첫 줄 표지와 분석 결과(clean_tuck.json · scene.txt)가 있어야 끝난 판으로 본다.
# 분석 전에 DONE을 쓰던 옛 실행기의 표지는 끝난 판으로 보지 않는다(판 전 검토 뒤 고침)
DONE_TAG="run_tuck_b analysis v1"
done_ok() { [ "$(head -n 1 "$1/DONE" 2>/dev/null)" = "$DONE_TAG" ] && [ -s "$1/clean_tuck.json" ] && [ -s "$1/scene.txt" ] && [ -s "$1/tuck_b.json" ]; }

# 시험 고리: TUCK_HOOK 파일이 있으면 여기서 읽는다(test_run_tuck.py가 잠금 · 빌드 확인을 끄고 판 · 검사 · 분석을 가짜로 바꾼다).
# 주지 않으면 아무것도 바뀌지 않는다. 고리는 잠금 · 가드를 끄므로 결과 뿌리 R을 직접 준 임시 폴더에서만 받는다:
# R을 주지 않았거나(기본값은 실제 자리) ~/gz_runs 아래면 아무것도 만들기 전에 끝 코드 1로 멈춘다(판 전 검토 뒤 고침, 셋째)
if [ -n "${TUCK_HOOK:-}" ]; then
  case "$(readlink -m "${R_GIVEN:-$HOME/gz_runs/tuck1212}")/" in
    "$(readlink -m "$HOME/gz_runs")"/*) echo "TUCK_HOOK refused: result root ${R_GIVEN:-(not given)} is under $HOME/gz_runs"; exit 1 ;;
  esac
  # shellcheck disable=SC1090
  . "$TUCK_HOOK"
fi

heavy_check || exit 1
slot_ok || exit 1
need_build || exit 1
mkdir -p "$OUT"
guard_on
lpid=""; bpid=""
trap 'stop_group "$bpid"; [ -n "$lpid" ] && kill -0 "$lpid" 2>/dev/null && stop_launch "${out:-$R}"; gz_guard_post > /dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
ros_env "$DOMAIN" "tuck1212_$$" || exit 1
band_ok || exit 1
src_params=$(python3 -c "from fleet_core.common.params import DEFAULT_PARAMS; print(DEFAULT_PARAMS)") || exit 1
sed -E "s/^clean_max_laps: [0-9]+( |\$)/clean_max_laps: 1\1/" "$src_params" > "$PARAMS" || exit 1
[ "$(grep -c '^clean_max_laps: 1 ' "$PARAMS")" = 1 ] || { say "params: clean_max_laps 1 not set in $PARAMS"; exit 1; }
[ "$(diff "$src_params" "$PARAMS" | grep -c '^[<>]')" = 2 ] || { say "params: more than clean_max_laps changed"; exit 1; }
say "params: $PARAMS from $src_params (clean_max_laps 1, tuck clear $(sed -n 's/^clean_tuck_clear_m: *\([0-9.]*\).*/\1/p' "$PARAMS"))"

status=0
say "tuck start: N=$N first=$FIRST build=$BUILD_DIR domain=$DOMAIN slot=$HEAVY_LOCK partition=$GZ_PARTITION chain=$GZ_CHAIN"
for i in $(seq "$FIRST" $((FIRST + N - 1))); do
  RUN=$OUT/${i}_tuck
  done_ok "$RUN" && { say "${i}_tuck done before, skip"; continue; }
  [ -e "$RUN/DONE" ] && say "${i}_tuck has an old or incomplete DONE: not finished"
  if [ -e "$RUN/VALID" ]; then
    say "${i}_tuck valid before, analysis only"
    analyze "$RUN" "${i}_tuck" || worse 5
    continue
  fi
  if [ -e "$RUN" ]; then
    move_aside "$RUN" aborted || { say "cannot move ${i}_tuck aside: stop"; exit 1; }
  fi
  last=""
  for try in 1 2; do
    say "${i}_tuck try $try start"
    ms0=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' 2>/dev/null | wc -l)
    one "$RUN"; rc=$?
    [ $rc = 0 ] || { say "${i}_tuck stopped (rc=$rc: 5 precheck, 75 guard)"; exit 1; }
    check=$(python3 "$JUDGE" --check "$RUN" 2>"$RUN/check.err"); crc=$?
    say "${i}_tuck try $try check rc=$crc $check"
    kind=$(python3 "$TCHECK" reasons "$crc" "$check" 2>>"$RUN/check.err") || kind="check 실패"
    # 판 중 가드 감시자 멈춤(memstop_ 표지)은 옛 h4_judge --check가 못 잡는다(창 2 12-12 알림): 무효 까닭 memstop으로 더한다
    gstop=$(( $(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' 2>/dev/null | wc -l) - ms0 ))
    if [ "$gstop" -gt 0 ]; then
      say "${i}_tuck try $try guard watcher stopped the run ($gstop memstop mark)"
      echo "[${i}_tuck] GUARD_MEMSTOP during the run" >> "$RUN/run_meta.txt"
      case "|$kind|" in *"|memstop|"*) ;; *) kind=${kind:+$kind|}memstop ;; esac
    fi
    if [ $crc = 0 ] && [ -z "$kind" ]; then
      date -Is > "$RUN/VALID"
      analyze "$RUN" "${i}_tuck" || worse 5
      break
    fi
    say "${i}_tuck try $try invalid: ${kind:-check 실패}"
    [ -n "$kind" ] || kind="check 실패"
    move_aside "$RUN" "invalid_$try" || { say "cannot move ${i}_tuck aside: stop"; exit 1; }
    if [ -n "$last" ]; then
      python3 "$TCHECK" same "$last" "$kind"; src=$?
      [ $src = 0 ] && { say "${i}_tuck invalid twice with a shared reason (before: $last; now: $kind): stop"; exit 4; }
      [ $src = 1 ] || { say "${i}_tuck reason compare failed (rc=$src): stop"; exit 4; }
    fi
    [ "$try" = 2 ] && { say "${i}_tuck invalid twice for different reasons: undetermined"; worse 3; }
    last=$kind
  done
done
# 통합 표 · 장면 수는 끝난 판(태그 있는 DONE)만 넣는다(판 전 검토 뒤 고침, 셋째)
mapfile -t done_runs < <(for d in "$OUT"/*_tuck; do done_ok "$d" && echo "$d"; done)
if [ ${#done_runs[@]} -gt 0 ]; then
  python3 "$SPINS" "${done_runs[@]/%//clean_tuck.json}" --md "$OUT/clean_tuck_table.md" --json "$OUT/clean_tuck_all.json" > /dev/null 2> "$OUT/clean_tuck_table.err"
  say "tuck table: $OUT/clean_tuck_table.md ($(for d in "${done_runs[@]}"; do cat "$d/scene.txt"; done | sort | uniq -c | tr '\n' ';'))"
fi
if [ ${#done_runs[@]} -gt 0 ]; then
  python3 "$BJUDGE" --table "${done_runs[@]/%//tuck_b.json}" --md "$OUT/tuck_b_table.md" --json "$OUT/tuck_b_all.json" > /dev/null 2> "$OUT/tuck_b_table.err"
  say "B verdict: $(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["verdict"])' "$OUT/tuck_b_all.json" 2>/dev/null)"
fi
say "tuck end status=$status"
exit $status
