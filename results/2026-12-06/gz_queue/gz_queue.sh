#!/usr/bin/env bash
# 12-06 Gazebo 줄 차례 사슬(주 세션): 일마다 그 worktree를 증분 빌드한 뒤 판 전 기준(각 브랜치 문서)의 명령대로 돈다.
# 사용(WSL): bash gz_queue.sh <일...>   일: g11 g12 g13 g15 g14b. 무거운 실행 잠금을 사슬 내내 쥔다.
# 일 사이에 멈춤 파일(gzq_pause)이 있으면 다음 일을 시작하지 않고 끝낸다(끝 코드 10). 끝난 일은 <일>.done 표시로 건너뛴다.
SP=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad
WTS=/mnt/c/Users/pjw/ros2camp/wt
Q=$HOME/gz_runs/queue_12_06
mkdir -p "$Q"
export ROS_DOMAIN_ID=86
LOCKD=/mnt/c/Users/pjw/ros2camp/.heavy_run.lock
until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
echo "gz_queue $$ $(date -Is)" > "$LOCKD/owner"
trap 'rm -rf "$LOCKD"' EXIT
source /opt/ros/jazzy/setup.bash
for f in $HOME/ros2_deps_ws/install/setup.bash $HOME/pinky_deps_ws/install/setup.bash; do [ -f "$f" ] && source "$f"; done

build() {  # worktree이름 -> ~/gg_build/<이름>
  local wt=$WTS/$1 b=$HOME/gg_build/$1
  echo "build $1 start $(date +%T) HEAD $(git -C "$wt" rev-parse --short=8 HEAD) dirty=[$(git -C "$wt" status --porcelain -- pode pc sim tools | head -3 | tr '\n' ' ')]"
  ( MAKEFLAGS=-j4 colcon build --base-paths "$wt" --build-base "$b/build" --install-base "$b/install" \
      --packages-up-to fleet_gz_sim pode_fsm pode_nav_config fleet_core \
      --packages-skip pode_rl_controller pode_compute_bench --packages-skip-regex 'learning.*' ) > "$Q/build_$1.log" 2>&1
  local rc=$?; tail -3 "$Q/build_$1.log"; echo "build $1 end $(date +%T) rc=$rc"; return $rc
}
envset() {  # worktree이름: 빌드 install을 source한 셸
  source "$SP/env.sh"; set +u; source "$HOME/gg_build/$1/install/setup.bash"
}
leftovers() {  # 판 뒤 남은 프로세스(gz · launch · nav2)를 30 s 기다리고, 남으면 적고 죽인다
  for _ in $(seq 30); do pgrep -f "gz sim|ros2 launch|component_container|bt_navigator|controller_server" > /dev/null || return 0; sleep 1; done
  echo "!!! leftovers after run: $(pgrep -af 'gz sim|ros2 launch|component_container' | head -5 | tr '\n' ';')"
  pkill -INT -f "ros2 launch" 2>/dev/null; sleep 5; pkill -9 -f "gz sim|component_container|bt_navigator|controller_server" 2>/dev/null; sleep 3
}

job_g11() {
  build w6-locwatch || return 7
  ( envset w6-locwatch; BUILD_DIR=$HOME/gg_build/w6-locwatch DOMAIN=86 bash "$WTS/w6-locwatch/results/2026-12-06/loc_trust/gz/run_g11.sh" "$HOME/gz_runs/loc_trust_gz" )
  python3 "$WTS/w6-locwatch/results/2026-12-06/loc_trust/gz/g11_judge.py" "$HOME/gz_runs/loc_trust_gz" > "$HOME/gz_runs/loc_trust_gz/judge.txt" 2>&1
  tail -3 "$HOME/gz_runs/loc_trust_gz/judge.txt"
}

job_g12() {
  build w6-btorder || return 7
  local O=$HOME/gz_runs/bt_start_order C=$WTS/w6-btorder/results/2026-12-06/bt_start_order/check_log.sh
  mkdir -p "$O"
  ( envset w6-btorder; cd "$O" || exit 1
    echo "old_late start $(date +%T)"
    timeout -s INT -k 30 90 ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false nav_log_level:=info \
      bt_after_plan_keep:=false plan_keep_delay_s:=30 > old_late.log 2>&1; echo "old_late rc=$?"; leftovers
    echo "new_late start $(date +%T)"
    timeout -s INT -k 30 90 ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false nav_log_level:=info \
      plan_keep_delay_s:=30 > new_late.log 2>&1; echo "new_late rc=$?"; leftovers
    for i in 1 2 3 4 5; do
      echo "cold_$i start $(date +%T)"
      timeout -s INT -k 30 300 ros2 launch fleet_gz_sim gz.launch.py gui:=false rviz:=none nav_log_level:=info \
        fleet:=false > cold_$i.log 2>&1; echo "cold_$i rc=$?"; leftovers
    done
    { echo "== old_late (expect FAIL)"; bash "$C" --expect 1 old_late.log
      echo "== new_late (expect PASS)"; bash "$C" --expect 1 new_late.log
      echo "== cold (expect PASS x5)"; for i in 1 2 3 4 5; do bash "$C" --expect 3 --idle cold_$i.log; done
      echo "== lines"; grep -c "Error loading XML" old_late.log new_late.log cold_*.log
      grep -h "compute_path_keep is up" new_late.log cold_*.log | head -8; } > judge.txt 2>&1
    cat judge.txt )
}

job_g13() {
  build w6-recovery || return 7
  local WT=$WTS/w6-recovery O=$HOME/gz_runs/blocked_recovery
  mkdir -p "$O"
  ( envset w6-recovery; cd "$WT" || exit 1
    git show origin/exp/mppi-0b6-2026-12-03:docs/mppi_sim_tune_2026-12-02/e3_box.yaml > "$O/br_e3_box.yaml" || exit 1
    DEMO=$WT/docs/mppi_light_2026-11-27/gz_demo.yaml BOXED=$WT/results/2026-12-06/blocked_recovery/gz_boxed.yaml E3=$O/br_e3_box.yaml
    export BENCH_DOMAIN=86 BENCH_CONTROLLERS=FollowPathGoal BENCH_LOCK= BENCH_PEOPLE_DIAG=
    ON="blocked_recovery:=true scan_filter:=false" OFF="scan_filter:=false"
    run() { echo "== $1 start $(date -Is)"; BENCH_REPEATS=$2 BENCH_LAUNCH_ARGS="$3" BENCH_CONFIG=$4 \
              tools/nav_bench/run_bench.sh "$O/$1" "${@:5}"; echo "== $1 end $(date -Is) rc=$?"; }
    run off 10 "$OFF" "$DEMO" f_cart h_block
    run on 10 "$ON" "$DEMO" f_cart h_block
    run off_e3 10 "$OFF" "$E3" e3_box
    run on_e3 10 "$ON" "$E3" e3_box
    run on_boxed 3 "$ON" "$BOXED" r_boxed
    run off_boxed 1 "$OFF" "$BOXED" r_boxed
    for o in off on; do
      python3 tools/nav_bench/report.py --config "$DEMO" --legs "$O/$o/legs" --out "$O/$o/report"
      python3 tools/nav_bench/backup_report.py --config "$DEMO" --legs "$O/$o/legs" --out "$O/$o/backups.csv"; done
    for o in off_e3 on_e3; do
      python3 tools/nav_bench/report.py --config "$E3" --legs "$O/$o/legs" --out "$O/$o/report"
      python3 tools/nav_bench/backup_report.py --config "$E3" --legs "$O/$o/legs" --out "$O/$o/backups.csv"; done
    for o in off_boxed on_boxed; do
      python3 tools/nav_bench/backup_report.py --config "$BOXED" --legs "$O/$o/legs" \
        --logs "$O/$o"/r_boxed/launch_*.out --out "$O/$o/backups.csv"; done
    echo "g13 reports done $(date -Is)" )
}

job_g15() {
  build w6-oexit || return 7
  local P=$WTS/w6-oexit/results/2026-12-06/o_exit_arc O=$HOME/gz_runs/o_exit_arc
  mkdir -p "$O"
  ( envset w6-oexit
    k=0
    for c in off on off on off on; do
      k=$((k + 1)); out=$O/run${k}_$c; mkdir -p "$out"
      echo "run${k}_$c start $(date -Is)"
      setsid ros2 bag record -o "$out/bag" -s mcap /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth \
        /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel /central/events /pode1/state /pode2/state /pode3/state \
        > "$out/bag.log" 2>&1 &
      bpid=$!
      timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
        sim_dock_stub:=true gui:=false rviz:=none fleet_record:=true \
        fleet_params_file:="$P/fleet_params_o_exit_arc_$c.yaml" result_dir:="$out" > "$out/launch.log" 2>&1
      echo "run${k}_$c launch rc=$? $(date -Is)"
      kill -INT -- -"$bpid" 2>/dev/null || kill -INT "$bpid"; for _ in $(seq 30); do kill -0 "$bpid" 2>/dev/null || break; sleep 1; done
      leftovers
    done
    python3 "$P/o_exit_gz.py" "$O"/run*_* > "$O/o_exit_gz.txt" 2>&1; echo "o_exit_gz rc=$?"; tail -5 "$O/o_exit_gz.txt" )
}

job_g14b() {
  build w6-footprint || return 7
  local O=$HOME/gz_runs/footprint_b
  mkdir -p "$O"
  ( envset w6-footprint
    k=0
    for c in off on on off off on; do
      k=$((k + 1)); fp=false; [ "$c" = on ] && fp=true
      echo "run${k}_$c start $(date -Is)"
      timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 gui:=false rviz:=none \
        sim_dock_stub:=true fixed_line_collision_check:=true fleet_record:=true \
        result_dir:="$O/run${k}_$c" fsm_block_footprint:=$fp > "$O/run${k}_$c.launch.log" 2>&1
      echo "run${k}_$c rc=$? $(date -Is)"; leftovers
    done
    python3 -m fleet_gz_sim.footprint_judge events "$O"/run*_*/events.csv > "$O/events_judge.txt" 2>&1
    echo "footprint_judge rc=$?"; cat "$O/events_judge.txt" | tail -8 )
}

for j in "$@"; do
  if [ -e "$SP/gzq_pause" ]; then echo "$(date +%T) pause file, stop before $j"; exit 10; fi
  [ -e "$Q/$j.done" ] && { echo "$(date +%T) skip $j (done)"; continue; }
  echo "$(date -Is) JOB $j start"
  "job_$j"; rc=$?
  echo "$(date -Is) JOB $j end rc=$rc"
  [ $rc = 0 ] && touch "$Q/$j.done"
done
echo "GZQ DONE $(date -Is)"
