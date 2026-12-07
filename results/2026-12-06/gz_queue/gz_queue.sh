#!/usr/bin/env bash
# 12-06 Gazebo 줄 차례 사슬(주 세션): 일마다 그 worktree를 증분 빌드한 뒤 판 전 기준(각 브랜치 문서)의 명령대로 돈다.
# 사용(WSL): bash gz_queue.sh <일...>   일: g11 g12 g13 g15 g14b. 무거운 실행 잠금을 사슬 내내 쥔다.
# 일 사이에 멈춤 파일(gzq_pause)이 있으면 다음 일을 시작하지 않고 끝낸다(끝 코드 10).
# 일의 끝 코드: 0 = 모든 판이 돌고 판정 도구가 출력을 냈다(<일>.done 표시, 다시 부르면 건너뜀). 합격 여부는 일마다 judge 파일에 있다.
#   0이 아니면 판 · 빌드 · 도구 가운데 실패가 있었다(.done 없음). 사슬 끝 코드는 실패한 일이 하나라도 있으면 1.
# 결과 폴더가 이미 있으면 <폴더>.old.<시각>으로 옮기고 새로 돈다(옛 기록과 섞지 않음).
# 판 사이 정리는 이 사슬의 도메인(ROS_DOMAIN_ID=86) 환경을 가진 프로세스만 죽인다(셸 · 이 사슬의 조상은 뺌).
#   정리가 실패하면(죽여도 남음) 사슬 전체를 그 자리에서 멈춘다(끝 코드 1, 다음 일을 시작하지 않음).
#   예외: G11 판 스크립트(run_g11.sh, 기준 브랜치 파일)는 판마다 전역 `pkill -f "gz sim"`을 한다. 무거운 실행 잠금을 쥔
#   동안에는 다른 Gazebo가 돌지 않으므로(12-05 G0: Gazebo는 한 번에 하나) 그대로 쓴다.
# G14 칸 B 보충은 쪽마다 2판까지: 계획 규칙 "같은 실패 2번이면 멈추고 적기".
# WSL git은 Windows worktree를 읽지 못하므로 Windows git(interop)을 부른다.
SP=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad
WTS=/mnt/c/Users/pjw/ros2camp/wt
Q=$HOME/gz_runs/queue_12_06
DOM=86
mkdir -p "$Q"
rm -f "$Q/ABORT"
GIT="/mnt/c/Program Files/Git/cmd/git.exe"
win() { echo "C:/${1#/mnt/c/}"; }
export ROS_DOMAIN_ID=$DOM
# 12-07: 차례 사슬이 잠금을 내내 쥘 때는 GZQ_LOCK= 로 이 잠금을 끈다
LOCKD=${GZQ_LOCK-/mnt/c/Users/pjw/ros2camp/.heavy_run.lock}
if [ -n "$LOCKD" ]; then
  until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
  echo "gz_queue $$ $(date -Is)" > "$LOCKD/owner"
  trap 'rm -rf "$LOCKD"' EXIT
fi
# 12-07 메모리 안전장치: 차례 사슬이 GZ_GUARD(gz_guard.sh 경로)를 주면 판마다 앞 · 뒤에서 부른다(없으면 아무것도 안 함)
if [ -n "${GZ_GUARD:-}" ]; then . "$GZ_GUARD" || exit 1; fi
gz_hook_pre() { if type gz_guard_pre >/dev/null 2>&1; then gz_guard_pre; else return 0; fi; }
gz_hook_post() { if type gz_guard_post >/dev/null 2>&1; then gz_guard_post; else return 0; fi; }
source /opt/ros/jazzy/setup.bash
for f in $HOME/ros2_deps_ws/install/setup.bash $HOME/pinky_deps_ws/install/setup.bash; do [ -f "$f" ] && source "$f"; done

fresh() {  # 결과 폴더를 새로: 있으면 옆으로 옮긴다(옮기기 실패 · 이름 충돌이면 1, 원본은 그대로)
  if [ -e "$1" ]; then
    local old; old="$1.old.$(date +%m%d_%H%M%S_%N)"
    [ -e "$old" ] && { echo "!!! archive name exists: $old"; return 1; }
    mv "$1" "$old" || { echo "!!! could not move $1"; return 1; }
    echo "moved old $1 -> $old"
  fi
  mkdir -p "$1"
}
build() {  # worktree이름 -> ~/gg_build/<이름>
  local wt=$WTS/$1 b=$HOME/gg_build/$1
  local head; head=$("$GIT" -C "$(win "$wt")" rev-parse --short=8 HEAD) || { echo "!!! git failed for $1"; return 7; }
  echo "build $1 start $(date +%T) HEAD $head dirty=[$("$GIT" -C "$(win "$wt")" status --porcelain -- pode pc sim interfaces tools | head -3 | tr '\n' ' ')]"
  ( MAKEFLAGS=-j4 colcon build --base-paths "$wt" --build-base "$b/build" --install-base "$b/install" \
      --packages-up-to fleet_gz_sim pode_fsm pode_nav_config fleet_core \
      --packages-skip pode_rl_controller pode_compute_bench --packages-skip-regex 'learning.*' ) > "$Q/build_$1.log" 2>&1
  local rc=$?; tail -3 "$Q/build_$1.log"; echo "build $1 end $(date +%T) rc=$rc"; return $rc
}
envset() {  # worktree이름: 빌드 install을 source한 셸
  source "$SP/env.sh"; set +u; export ROS_DOMAIN_ID=$DOM; source "$HOME/gg_build/$1/install/setup.bash"
  # WSLg는 d3d12가 없으면 lidar를 CPU로 그려 실시간 비가 0.4로 떨어진다(G14 · G15)
  if grep -qi microsoft /proc/version 2>/dev/null; then export GALLIUM_DRIVER=d3d12; unset LIBGL_ALWAYS_SOFTWARE; fi
  echo "render env: GALLIUM_DRIVER=${GALLIUM_DRIVER:-} LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-}"
}
ancestors() {  # 지금 셸부터 init까지
  local p=$BASHPID
  while [ -n "$p" ] && [ "$p" -gt 1 ]; do echo "$p"; p=$(sed 's/.*) //' "/proc/$p/stat" 2>/dev/null | cut -d' ' -f2); done
}
ours() {  # 이 도메인 환경을 가진 모든 프로세스(이 사슬의 조상과 셸 · 작은 도구는 뺌)
  local anc d p c
  anc=" $(ancestors | tr '\n' ' ') "
  for d in /proc/[0-9]*; do
    p=${d#/proc/}
    case "$anc" in *" $p "*) continue ;; esac
    c=$(cat "$d/comm" 2>/dev/null) || continue
    case $c in bash|sh|sleep|seq|cat|tr|grep|sed|cut|awk|pgrep|tee|head|tail|date|mkdir|python3-c) continue ;; esac
    { tr '\0' '\n' < "$d/environ"; } 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$DOM" && echo "$p"
  done
}
leftovers() {  # 판 뒤 남은 이 도메인 프로세스: 30 s 기다림 → INT → 10 s → KILL. 그래도 남으면 1(일을 멈춘다)
  local _ ps
  for _ in $(seq 30); do [ -z "$(ours)" ] && { gz_hook_post || return 1; return 0; }; sleep 1; done
  ps=$(ours); echo "!!! leftovers after run (domain $DOM): $(for p in $ps; do tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | cut -c1-80; echo -n ';'; done)"
  kill -INT $ps 2>/dev/null; sleep 10
  ps=$(ours); [ -n "$ps" ] && { kill -9 $ps 2>/dev/null; sleep 3; }
  ps=$(ours); [ -z "$ps" ] && { gz_hook_post || return 1; return 0; }
  echo "!!! could not clear: $ps"; touch "$Q/ABORT"; return 1
}

job_g11() {
  build w6-locwatch || return 7
  local R=$HOME/gz_runs/loc_trust_gz D=$WTS/w6-locwatch/results/2026-12-06/loc_trust/gz jrc=0 n
  fresh "$R" || return 6
  ( envset w6-locwatch
    for n in a1 b1 bb1 c10a c20 a2 b2 bb2 c10b c30 a3 d1; do
      gz_hook_pre || exit 75
      BUILD_DIR=$HOME/gg_build/w6-locwatch DOMAIN=$DOM bash "$D/run_g11.sh" "$R" "$n"; leftovers || exit 1
    done
    # 기준 3절: 버린 판(로봇 셋 모두 'start pose check on' 없음, 판정 도구와 같은 규칙)은 같은 경우를 _r로 한 번 더
    for n in a1 b1 bb1 c10a c20 a2 b2 bb2 c10b c30 a3 d1; do
      grep -q "start pose check on" "$R/$n/launch.log" 2>/dev/null && continue
      echo "rerun discarded $n as ${n}_r"
      gz_hook_pre || exit 75
      BUILD_DIR=$HOME/gg_build/w6-locwatch DOMAIN=$DOM bash "$D/run_g11.sh" "$R" "${n}_r"; leftovers || exit 1
      grep -q "start pose check on" "$R/${n}_r/launch.log" 2>/dev/null && continue
      echo "!!! $n discarded twice: stop G11 runs (criteria 3)"; exit 1
    done ) || jrc=1
  python3 "$D/g11_judge.py" "$R" > "$R/judge.txt" 2>&1 || true
  grep -q "^== G11:" "$R/judge.txt" || { echo "g11 judge gave no verdict"; jrc=1; }
  tail -4 "$R/judge.txt"; return $jrc
}

job_g12() {
  build w6-btorder || return 7
  local O=$HOME/gz_runs/bt_start_order C=$WTS/w6-btorder/results/2026-12-06/bt_start_order/check_log.sh jrc=0
  fresh "$O" || return 6
  ( envset w6-btorder; cd "$O" || exit 1
    okrc() { case $1 in 0|124) ;; *) echo "!!! $2 launch rc=$1 (expected 0 or 124 = ended by timeout)"; bad=1 ;; esac; }
    bad=0
    gz_hook_pre || exit 75; echo "old_late start $(date +%T)"
    setsid timeout -s INT -k 30 90 ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false nav_log_level:=info \
      bt_after_plan_keep:=false plan_keep_delay_s:=30 > old_late.log 2>&1; r=$?; echo "old_late rc=$r"; okrc $r old_late; leftovers || exit 1
    gz_hook_pre || exit 75; echo "new_late start $(date +%T)"
    setsid timeout -s INT -k 30 90 ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false nav_log_level:=info \
      plan_keep_delay_s:=30 > new_late.log 2>&1; r=$?; echo "new_late rc=$r"; okrc $r new_late; leftovers || exit 1
    for i in 1 2 3 4 5; do
      gz_hook_pre || exit 75; echo "cold_$i start $(date +%T)"
      setsid timeout -s INT -k 30 300 ros2 launch fleet_gz_sim gz.launch.py gui:=false rviz:=none nav_log_level:=info \
        fleet:=false > cold_$i.log 2>&1; r=$?; echo "cold_$i rc=$r"; okrc $r cold_$i; leftovers || exit 1
    done
    chk() {  # check_log 끝 줄은 PASS · FAIL 가운데 하나여야 한다(아니면 도구 오류)
      local out; out=$(bash "$C" "$@" | tail -1)
      case $out in PASS|FAIL) echo "$out" ;; *) echo "TOOLERR"; touch tool_error ;; esac
    }
    rm -f tool_error
    { ol=$(chk --expect 1 old_late.log); ox=$(grep -c "Error loading XML" old_late.log)
      nl=$(chk --expect 1 new_late.log); nx=$(grep -c "Error loading XML" new_late.log)
      cp=0; for i in 1 2 3 4 5; do r=$(chk --expect 3 --idle cold_$i.log); echo "cold_$i: $r"; [ "$r" = PASS ] && cp=$((cp + 1)); done
      echo "old_late: check_log $ol, 'Error loading XML' $ox lines (재현 = FAIL이고 1줄 이상)"
      echo "new_late: check_log $nl, 'Error loading XML' $nx lines (통과 = PASS이고 0줄)"
      echo "cold PASS $cp/5"
      if [ "$ol" != FAIL ] || [ "$ox" -eq 0 ]; then echo "== G12: 판정 못 함 (옛 순서에서 늦은 plan_keep 경합이 재현되지 않음; cold $cp/5는 따로 적음)"
      elif [ "$nl" = PASS ] && [ "$nx" -eq 0 ] && [ $cp -eq 5 ]; then echo "== G12: 합격"
      else echo "== G12: 불합격"; fi
      echo "== lines"; grep -h "compute_path_keep is up\|waiting for compute_path_keep" new_late.log cold_*.log | head -8; } > judge.txt 2>&1
    cat judge.txt; [ -e tool_error ] && { echo "!!! check_log tool error"; exit 1; }; exit $bad ) || jrc=1
  grep -q "^== G12:" "$O/judge.txt" 2>/dev/null || jrc=1
  return $jrc
}

job_g13() {
  build w6-recovery || return 7
  local WT=$WTS/w6-recovery O=$HOME/gz_runs/blocked_recovery
  fresh "$O" || return 6
  ( envset w6-recovery; cd "$WT" || exit 1; jrc=0
    "$GIT" -C "$(win "$WT")" show origin/exp/mppi-0b6-2026-12-03:docs/mppi_sim_tune_2026-12-02/e3_box.yaml > "$O/br_e3_box.yaml" || exit 1
    [ -s "$O/br_e3_box.yaml" ] || exit 1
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
  fresh "$O" || return 6
  ( envset w6-oexit; k=0; jrc=0
    for c in off on off on off on; do
      k=$((k + 1)); out=$O/run${k}_$c
      gz_hook_pre || exit 75
      mkdir -p "$out"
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
      # 깨끗이 끝난 bag: 'Recording...'과 'Recording stopped'가 있고 metadata.yaml이 있다(닫을 때 쓴다)
      if ! grep -q "Recording\.\.\." "$out/bag.log" || ! grep -q "Recording stopped" "$out/bag.log" || [ ! -f "$out/bag/metadata.yaml" ]; then
        echo "!!! run${k}_$c bag did not record or close cleanly (see bag.log)"; jrc=1
      fi
      leftovers || exit 1
    done
    python3 "$P/o_exit_gz.py" "$O"/run*_* > "$O/o_exit_gz.txt" 2>&1 || jrc=1
    echo "o_exit_gz done jrc=$jrc"; tail -5 "$O/o_exit_gz.txt"; exit $jrc )
}

job_g14b() {
  build w6-footprint || return 7
  local O=$HOME/gz_runs/footprint_b
  fresh "$O" || return 6
  ( envset w6-footprint; k=0; jrc=0; declare -A valid=([on]=0 [off]=0) extra=([on]=0 [off]=0)
    one() {  # $1 = on|off. 기준 3.2절: real_time_factor ≥ 0.9가 유효 판
      k=$((k + 1)); local c=$1 fp=false; [ "$c" = on ] && fp=true
      local out=$O/run${k}_$c
      gz_hook_pre || exit 75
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
    ev=$(grep -E '^run[0-9]+_(on|off) valid ' "$O/validity.txt" | awk -v O="$O" '{print O "/" $1 "/events.csv"}')
    # shellcheck disable=SC2086
    python3 -m fleet_gz_sim.footprint_judge events $ev > "$O/events_judge.txt" 2>&1 || jrc=1
    echo "footprint_judge (valid runs only) done jrc=$jrc"; tail -8 "$O/events_judge.txt"; exit $jrc )
}

job_g14a() {  # G14 칸 A(README 3.1절): 선 옆 상자 D2, 한 대. 끔 · 켬 · 켬 · 끔 · 끔 · 켬 · 켬 · 끔 · 끔 · 켬
  # 버린 판(footprint_judge의 valid 거짓)은 같은 쪽으로 바로 하나 더 돈다(README 3.1절). 쪽마다 더 도는 판은 2판까지이고,
  # 같은 쪽에서 세 번째로 버리면 칸을 멈춘다("같은 실패 2번이면 멈추고 적기"). JSON이 없거나 판정 도구가 실패하면 도구 오류로 일을 멈춘다.
  build w6-footprint || return 7
  local O=$HOME/gz_runs/footprint_a
  fresh "$O" || return 6
  ( envset w6-footprint; cd "$O" || exit 1; k=0; jrc=0; last=""; declare -A valid=([on]=0 [off]=0) extra=([on]=0 [off]=0)
    one() {  # $1 = on|off. 끝나면 last = valid | discarded | toolerr
      k=$((k + 1)); local c=$1 fp=false; [ "$c" = on ] && fp=true
      local n=run${k}_$c v rc lp
      gz_hook_pre || exit 75
      echo "$n start $(date -Is)"
      setsid ros2 launch fleet_gz_sim one_pode.launch.py layout:=d2 start:=N_W obstacles:=d2_side_box \
        fixed_line_collision_check:=true lidar_noise:=0.003 gui:=false rviz:=false \
        fsm_block_footprint:=$fp > "$O/$n.launch.log" 2>&1 &
      lp=$!
      # drive_check가 로봇 IDLE(자세 있음)과 상자(--wait-box 60)를 기다린 뒤 출발한다. 다리 한도 200 s.
      # 끝 코드가 0이 아니어도(다리 실패) 판 결과다. JSON이 없을 때만 도구 오류로 본다
      timeout -s INT -k 30 600 ros2 run fleet_gz_sim drive_check --plan side_box --wait-box 60 --timeout 200 --raw \
        --json "$O/$n.json" > "$O/$n.drive.log" 2>&1
      rc=$?; echo "$n drive_check rc=$rc $(date -Is)"
      kill -INT -- -"$lp" 2>/dev/null
      for _ in $(seq 30); do kill -0 "$lp" 2>/dev/null || break; sleep 1; done
      kill -0 "$lp" 2>/dev/null && { kill -TERM -- -"$lp" 2>/dev/null; sleep 5; kill -KILL -- -"$lp" 2>/dev/null; }
      leftovers || exit 1
      if [ ! -s "$O/$n.json" ]; then echo "$n TOOLERR no json (drive_check rc=$rc)" | tee -a "$O/validity.txt"; last=toolerr; return; fi
      local jo
      # 판정 도구의 끝 코드도 본다(한 줄을 낸 뒤 실패해도 도구 오류)
      if ! jo=$(python3 -m fleet_gz_sim.footprint_judge side_box "$O/$n.json" 2>>"$O/judge.err"); then
        echo "$n TOOLERR judge exited non-zero (see judge.err)" | tee -a "$O/validity.txt"; last=toolerr; return
      fi
      v=$(printf '%s\n' "$jo" \
          | python3 -c "import json,sys; d=json.loads(sys.stdin.readline()); print('valid' if d['valid'] else 'DISCARDED ' + ';'.join(d['invalid']))" 2>>"$O/judge.err")
      if [ -z "$v" ]; then echo "$n TOOLERR judge output unreadable (see judge.err)" | tee -a "$O/validity.txt"; last=toolerr; return; fi
      echo "$n $v" | tee -a "$O/validity.txt"
      if [ "$v" = valid ]; then valid[$c]=$((valid[$c] + 1)); last=valid; else last=discarded; fi
    }
    for c in off on on off off on on off off on; do
      one "$c"
      [ "$last" = toolerr ] && { echo "!!! tool error: stop cell A"; exit 1; }
      while [ "$last" = discarded ]; do
        if [ "${extra[$c]}" -ge 2 ]; then
          echo "!!! $c: third discarded run, stop cell A (same failure twice)" | tee -a "$O/validity.txt"; jrc=1; break 2
        fi
        extra[$c]=$((extra[$c] + 1)); one "$c"
        [ "$last" = toolerr ] && { echo "!!! tool error: stop cell A"; exit 1; }
      done
    done
    for c in off on; do
      [ "${valid[$c]}" -ge 5 ] || { echo "!!! $c valid ${valid[$c]}/5" | tee -a "$O/validity.txt"; jrc=1; }
    done
    python3 -m fleet_gz_sim.footprint_judge side_box "$O"/run*_*.json > "$O/side_box_judge.jsonl" 2>>"$O/judge.err" || jrc=1
    echo "footprint_judge side_box done jrc=$jrc"; tail -14 "$O/side_box_judge.jsonl"; exit $jrc )
}

any=0
for j in "$@"; do
  if [ -e "$SP/gzq_pause" ]; then echo "$(date +%T) pause file, stop before $j (failed job before: $any)"; [ $any = 1 ] && exit 1; exit 10; fi
  [ -e "$Q/$j.done" ] && { echo "$(date +%T) skip $j (done)"; continue; }
  echo "$(date -Is) JOB $j start"
  "job_$j"; rc=$?
  echo "$(date -Is) JOB $j end rc=$rc"
  if [ $rc = 0 ]; then touch "$Q/$j.done"; else any=1; fi
  if [ -e "$Q/ABORT" ]; then echo "$(date -Is) cleanup failed in $j: stop the chain"; exit 1; fi
done
echo "GZQ DONE $(date -Is) rc=$any"
exit $any
