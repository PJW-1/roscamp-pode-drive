#!/usr/bin/env bash
# 12-06 Gazebo 줄 차례 사슬(주 세션): 일마다 그 worktree를 증분 빌드한 뒤 판 전 기준(각 브랜치 문서)의 명령대로 돈다.
# 사용(WSL): bash gz_queue.sh <일...>   일: g11 g12 g13 g15 g14b. 무거운 실행 잠금을 사슬 내내 쥔다.
# 일 사이에 멈춤 파일(gzq_pause)이 있으면 다음 일을 시작하지 않고 끝낸다(끝 코드 10).
# 일의 끝 코드: 0 = 모든 판이 돌고 판정 도구가 출력을 냈다(<일>.done 표시, 다시 부르면 건너뜀). 합격 여부는 일마다 judge 파일에 있다.
#   0이 아니면 판 · 빌드 · 도구 가운데 실패가 있었다(.done 없음). 사슬 끝 코드는 실패한 일이 하나라도 있으면 1.
# 결과 폴더가 이미 있으면 <폴더>.old.<시각>으로 옮기고 새로 돈다(옛 기록과 섞지 않음).
# 판 사이 정리는 이 사슬의 도메인(ROS_DOMAIN_ID=86) 환경을 가진 프로세스만 죽인다(다른 도메인 사슬 · 시험은 건드리지 않음).
SP=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad
WTS=/mnt/c/Users/pjw/ros2camp/wt
Q=$HOME/gz_runs/queue_12_06
DOM=86
mkdir -p "$Q"
export ROS_DOMAIN_ID=$DOM
LOCKD=/mnt/c/Users/pjw/ros2camp/.heavy_run.lock
until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
echo "gz_queue $$ $(date -Is)" > "$LOCKD/owner"
trap 'rm -rf "$LOCKD"' EXIT
source /opt/ros/jazzy/setup.bash
for f in $HOME/ros2_deps_ws/install/setup.bash $HOME/pinky_deps_ws/install/setup.bash; do [ -f "$f" ] && source "$f"; done

fresh() {  # 결과 폴더를 새로: 있으면 옆으로 옮긴다
  if [ -e "$1" ]; then local old="$1.old.$(date +%H%M%S)"; mv "$1" "$old"; echo "moved old $1 -> $old"; fi
  mkdir -p "$1"
}
build() {  # worktree이름 -> ~/gg_build/<이름>
  local wt=$WTS/$1 b=$HOME/gg_build/$1
  echo "build $1 start $(date +%T) HEAD $(git -C "$wt" rev-parse --short=8 HEAD) dirty=[$(git -C "$wt" status --porcelain -- pode pc sim interfaces tools | head -3 | tr '\n' ' ')]"
  ( MAKEFLAGS=-j4 colcon build --base-paths "$wt" --build-base "$b/build" --install-base "$b/install" \
      --packages-up-to fleet_gz_sim pode_fsm pode_nav_config fleet_core \
      --packages-skip pode_rl_controller pode_compute_bench --packages-skip-regex 'learning.*' ) > "$Q/build_$1.log" 2>&1
  local rc=$?; tail -3 "$Q/build_$1.log"; echo "build $1 end $(date +%T) rc=$rc"; return $rc
}
envset() {  # worktree이름: 빌드 install을 source한 셸
  source "$SP/env.sh"; set +u; export ROS_DOMAIN_ID=$DOM; source "$HOME/gg_build/$1/install/setup.bash"
}
ours() {  # 이 도메인 환경을 가진 Gazebo · launch · Nav2 · bag 프로세스
  local p
  for p in $(pgrep -f "gz sim|ros2 launch|ros2 bag|component_container|bt_navigator|controller_server|parameter_bridge"); do
    [ "$p" = "$$" ] && continue
    tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$DOM" && echo "$p"
  done
}
leftovers() {  # 판 뒤 남은 이 도메인 프로세스: 30 s 기다림 → INT → 10 s → KILL. 그래도 남으면 1(일을 멈춘다)
  local _ ps
  for _ in $(seq 30); do [ -z "$(ours)" ] && return 0; sleep 1; done
  ps=$(ours); echo "!!! leftovers after run (domain $DOM): $(for p in $ps; do tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | cut -c1-80; echo -n ';'; done)"
  kill -INT $ps 2>/dev/null; sleep 10
  ps=$(ours); [ -n "$ps" ] && { kill -9 $ps 2>/dev/null; sleep 3; }
  ps=$(ours); [ -z "$ps" ] && return 0
  echo "!!! could not clear: $ps"; return 1
}

job_g11() {
  build w6-locwatch || return 7
  local R=$HOME/gz_runs/loc_trust_gz D=$WTS/w6-locwatch/results/2026-12-06/loc_trust/gz jrc=0 n
  fresh "$R"
  ( envset w6-locwatch
    for n in a1 b1 bb1 c10a c20 a2 b2 bb2 c10b c30 a3 d1; do
      BUILD_DIR=$HOME/gg_build/w6-locwatch DOMAIN=$DOM bash "$D/run_g11.sh" "$R" "$n"; leftovers || exit 1
    done
    # 기준 3절: 버린 판(로봇 셋 모두 'start pose check on' 없음, 판정 도구와 같은 규칙)은 같은 경우를 _r로 한 번 더
    for n in a1 b1 bb1 c10a c20 a2 b2 bb2 c10b c30 a3 d1; do
      grep -q "start pose check on" "$R/$n/launch.log" 2>/dev/null && continue
      echo "rerun discarded $n as ${n}_r"
      BUILD_DIR=$HOME/gg_build/w6-locwatch DOMAIN=$DOM bash "$D/run_g11.sh" "$R" "${n}_r"; leftovers || exit 1
    done ) || jrc=1
  python3 "$D/g11_judge.py" "$R" > "$R/judge.txt" 2>&1 || true
  grep -q "^== G11:" "$R/judge.txt" || { echo "g11 judge gave no verdict"; jrc=1; }
  tail -4 "$R/judge.txt"; return $jrc
}

job_g12() {
  build w6-btorder || return 7
  local O=$HOME/gz_runs/bt_start_order C=$WTS/w6-btorder/results/2026-12-06/bt_start_order/check_log.sh jrc=0
  fresh "$O"
  ( envset w6-btorder; cd "$O" || exit 1; rc_all=0
    echo "old_late start $(date +%T)"
    setsid timeout -s INT -k 30 90 ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false nav_log_level:=info \
      bt_after_plan_keep:=false plan_keep_delay_s:=30 > old_late.log 2>&1; echo "old_late rc=$?"; leftovers || exit 1
    echo "new_late start $(date +%T)"
    setsid timeout -s INT -k 30 90 ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false nav_log_level:=info \
      plan_keep_delay_s:=30 > new_late.log 2>&1; echo "new_late rc=$?"; leftovers || exit 1
    for i in 1 2 3 4 5; do
      echo "cold_$i start $(date +%T)"
      setsid timeout -s INT -k 30 300 ros2 launch fleet_gz_sim gz.launch.py gui:=false rviz:=none nav_log_level:=info \
        fleet:=false > cold_$i.log 2>&1; echo "cold_$i rc=$?"; leftovers || exit 1
    done
    { ol=$(bash "$C" --expect 1 old_late.log | tail -1); ox=$(grep -c "Error loading XML" old_late.log)
      nl=$(bash "$C" --expect 1 new_late.log | tail -1); nx=$(grep -c "Error loading XML" new_late.log)
      cp=0; for i in 1 2 3 4 5; do r=$(bash "$C" --expect 3 --idle cold_$i.log | tail -1); echo "cold_$i: $r"; [ "$r" = PASS ] && cp=$((cp + 1)); done
      echo "old_late: check_log $ol, 'Error loading XML' $ox lines (재현 = FAIL이고 1줄 이상)"
      echo "new_late: check_log $nl, 'Error loading XML' $nx lines (통과 = PASS이고 0줄)"
      echo "cold PASS $cp/5"
      if [ "$ol" != FAIL ] || [ "$ox" -eq 0 ]; then echo "== G12: 판정 못 함 (옛 순서에서 늦은 plan_keep 경합이 재현되지 않음; cold $cp/5는 따로 적음)"
      elif [ "$nl" = PASS ] && [ "$nx" -eq 0 ] && [ $cp -eq 5 ]; then echo "== G12: 합격"
      else echo "== G12: 불합격"; fi
      echo "== lines"; grep -h "compute_path_keep is up\|waiting for compute_path_keep" new_late.log cold_*.log | head -8; } > judge.txt 2>&1
    cat judge.txt ) || jrc=1
  grep -q "^== G12:" "$O/judge.txt" 2>/dev/null || jrc=1
  return $jrc
}

job_g13() {
  build w6-recovery || return 7
  local WT=$WTS/w6-recovery O=$HOME/gz_runs/blocked_recovery
  fresh "$O"
  ( envset w6-recovery; cd "$WT" || exit 1; jrc=0
    git show origin/exp/mppi-0b6-2026-12-03:docs/mppi_sim_tune_2026-12-02/e3_box.yaml > "$O/br_e3_box.yaml" || exit 1
    DEMO=$WT/docs/mppi_light_2026-11-27/gz_demo.yaml BOXED=$WT/results/2026-12-06/blocked_recovery/gz_boxed.yaml E3=$O/br_e3_box.yaml
    export BENCH_DOMAIN=$DOM BENCH_CONTROLLERS=FollowPathGoal BENCH_LOCK= BENCH_PEOPLE_DIAG=
    ON="blocked_recovery:=true scan_filter:=false" OFF="scan_filter:=false"
    run() {  # rc 1(장면 실패)은 적고 다음 칸으로, 다른 0 아닌 rc(잠금 · 메모리 · INT)는 일을 멈춘다
      echo "== $1 start $(date -Is)"
      BENCH_REPEATS=$2 BENCH_LAUNCH_ARGS="$3" BENCH_CONFIG=$4 tools/nav_bench/run_bench.sh "$O/$1" "${@:5}"
      local rc=$?; echo "== $1 end $(date -Is) rc=$rc"; leftovers || exit 1
      case $rc in 0) ;; 1) jrc=1 ;; *) exit "$rc" ;; esac
    }
    run off 10 "$OFF" "$DEMO" f_cart h_block
    run on 10 "$ON" "$DEMO" f_cart h_block
    run off_e3 10 "$OFF" "$E3" e3_box
    run on_e3 10 "$ON" "$E3" e3_box
    run on_boxed 3 "$ON" "$BOXED" r_boxed
    run off_boxed 1 "$OFF" "$BOXED" r_boxed
    for o in off on; do
      python3 tools/nav_bench/report.py --config "$DEMO" --legs "$O/$o/legs" --out "$O/$o/report" || jrc=1
      python3 tools/nav_bench/backup_report.py --config "$DEMO" --legs "$O/$o/legs" --out "$O/$o/backups.csv" || jrc=1; done
    for o in off_e3 on_e3; do
      python3 tools/nav_bench/report.py --config "$E3" --legs "$O/$o/legs" --out "$O/$o/report" || jrc=1
      python3 tools/nav_bench/backup_report.py --config "$E3" --legs "$O/$o/legs" --out "$O/$o/backups.csv" || jrc=1; done
    for o in off_boxed on_boxed; do
      python3 tools/nav_bench/backup_report.py --config "$BOXED" --legs "$O/$o/legs" \
        --logs "$O/$o"/r_boxed/launch_*.out --out "$O/$o/backups.csv" || jrc=1; done
    echo "g13 reports done $(date -Is) jrc=$jrc"; exit $jrc )
}

job_g15() {
  build w6-oexit || return 7
  local P=$WTS/w6-oexit/results/2026-12-06/o_exit_arc O=$HOME/gz_runs/o_exit_arc
  fresh "$O"
  ( envset w6-oexit; k=0; jrc=0
    for c in off on off on off on; do
      k=$((k + 1)); out=$O/run${k}_$c; mkdir -p "$out"
      echo "run${k}_$c start $(date -Is)"
      setsid ros2 bag record -o "$out/bag" -s mcap /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth \
        /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel /central/events /pode1/state /pode2/state /pode3/state \
        > "$out/bag.log" 2>&1 &
      bpid=$!
      setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
        sim_dock_stub:=true gui:=false rviz:=none fleet_record:=true \
        fleet_params_file:="$P/fleet_params_o_exit_arc_$c.yaml" result_dir:="$out" > "$out/launch.log" 2>&1
      lrc=$?; echo "run${k}_$c launch rc=$lrc $(date -Is)"; [ $lrc = 0 ] || jrc=1
      kill -INT -- -"$bpid" 2>/dev/null || kill -INT "$bpid"
      for _ in $(seq 30); do kill -0 "$bpid" 2>/dev/null || break; sleep 1; done
      if kill -0 "$bpid" 2>/dev/null; then
        echo "!!! run${k}_$c bag did not stop in 30 s: KILL (bag may be unreadable)"; kill -9 -- -"$bpid" 2>/dev/null; jrc=1; sleep 2
      fi
      wait "$bpid" 2>/dev/null
      grep -q "Recording" "$out/bag.log" || { echo "!!! run${k}_$c bag did not record (see bag.log)"; jrc=1; }
      leftovers || exit 1
    done
    python3 "$P/o_exit_gz.py" "$O"/run*_* > "$O/o_exit_gz.txt" 2>&1 || jrc=1
    echo "o_exit_gz done jrc=$jrc"; tail -5 "$O/o_exit_gz.txt"; exit $jrc )
}

job_g14b() {
  build w6-footprint || return 7
  local O=$HOME/gz_runs/footprint_b
  fresh "$O"
  ( envset w6-footprint; k=0; jrc=0; declare -A valid=([on]=0 [off]=0) extra=([on]=0 [off]=0)
    one() {  # $1 = on|off. 기준 3.2절: real_time_factor ≥ 0.9가 유효 판
      k=$((k + 1)); local c=$1 fp=false; [ "$c" = on ] && fp=true
      local out=$O/run${k}_$c
      echo "run${k}_$c start $(date -Is)"
      setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 gui:=false rviz:=none \
        sim_dock_stub:=true fixed_line_collision_check:=true fleet_record:=true \
        result_dir:="$out" fsm_block_footprint:=$fp > "$O/run${k}_$c.launch.log" 2>&1
      local rc=$?; echo "run${k}_$c rc=$rc $(date -Is)"; [ $rc = 0 ] || jrc=1
      leftovers || exit 1
      local rtf; rtf=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get('real_time_factor'))" "$out/fleet_check.json" 2>/dev/null)
      if python3 -c "import sys; sys.exit(0 if float(sys.argv[1]) >= 0.9 else 1)" "$rtf" 2>/dev/null; then
        valid[$c]=$((valid[$c] + 1)); echo "run${k}_$c valid rtf=$rtf" | tee -a "$O/validity.txt"
      else echo "run${k}_$c DISCARDED rtf=$rtf" | tee -a "$O/validity.txt"; fi
    }
    for c in off on on off off on; do one $c; done
    for c in off on; do  # 버린 판은 같은 쪽을 하나 더(쪽마다 2판까지, 그래도 모자라면 적고 멈춤)
      while [ "${valid[$c]}" -lt 3 ] && [ "${extra[$c]}" -lt 2 ]; do extra[$c]=$((extra[$c] + 1)); one $c; done
      [ "${valid[$c]}" -ge 3 ] || { echo "!!! $c valid ${valid[$c]}/3 after 2 extra runs" | tee -a "$O/validity.txt"; jrc=1; }
    done
    ev=$(grep " valid " "$O/validity.txt" | awk -v O="$O" '{print O "/" $1 "/events.csv"}')
    # shellcheck disable=SC2086
    python3 -m fleet_gz_sim.footprint_judge events $ev > "$O/events_judge.txt" 2>&1 || jrc=1
    echo "footprint_judge (valid runs only) done jrc=$jrc"; tail -8 "$O/events_judge.txt"; exit $jrc )
}

any=0
for j in "$@"; do
  if [ -e "$SP/gzq_pause" ]; then echo "$(date +%T) pause file, stop before $j"; exit 10; fi
  [ -e "$Q/$j.done" ] && { echo "$(date +%T) skip $j (done)"; continue; }
  echo "$(date -Is) JOB $j start"
  "job_$j"; rc=$?
  echo "$(date -Is) JOB $j end rc=$rc"
  if [ $rc = 0 ]; then touch "$Q/$j.done"; else any=1; fi
done
echo "GZQ DONE $(date -Is) rc=$any"
exit $any
