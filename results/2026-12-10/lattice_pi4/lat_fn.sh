# 라티스 Pi 4 계획 시간 측정 한 갈래(lattice_prep 4절 3 ~ 6번, pode2 · P-1). env_1210.sh 뒤에 source한다
#   lat_branch <갈래> [환경 변수 ...]   예: lat_branch lattice_noae_pad0 PLANNER=lattice GLOBAL_FOOTPRINT=poly GLOBAL_PAD=0 LATTICE_AE=off
# 순서: 스택 없음 확인 → (로봇) planner_server active까지 시간 재기 + start.sh → bag · CPU 기록 → IDLE → 파라미터 → 메모리
#       → plan_time.py 20회 → 메모리 → CPU 기록 끔 → 시작 기록 판정(G12 · G11 맞는 자리) → pode_down(스택 · bag)
# 바퀴는 움직이지 않는다: goal을 보내지 않고 관제도 띄우지 않는다. 실패하면 끝 코드 1(다음 갈래로 가지 않는다)
LR=/home/ane/ros2camp/wt/lattice-pi4-1210
LOUT=$LR/results/2026-12-10/lattice_pi4
rsh() { timeout -k 5 "${RSH_T:-60}" ssh -o ConnectTimeout=5 ${SSH[pode2]} "cd ~/nav2fleet_real || exit 1; $1"; }
lat_cpu_stop() {  # 우리 cpu_log.py일 때만 INT, 10 s 안에 안 끝나면 TERM
  rsh "[ -s logs/cpu_lat_$1.pid ] || exit 0; pid=\$(cat logs/cpu_lat_$1.pid)
    tr '\\0' ' ' 2> /dev/null < /proc/\$pid/cmdline | grep -qF -- 'cpu_log.py --out logs/cpu_lat_$1.csv' || { rm -f logs/cpu_lat_$1.pid; exit 0; }
    kill -INT \$pid; for _ in \$(seq 20); do kill -0 \$pid 2> /dev/null || { rm -f logs/cpu_lat_$1.pid; exit 0; }; sleep 0.5; done
    kill -TERM \$pid; sleep 1; kill -0 \$pid 2> /dev/null && { echo 'cpu 기록이 TERM 뒤에도 남음'; exit 1; }; rm -f logs/cpu_lat_$1.pid"
}
lat_branch() {
  local b=$1; shift; local envs="$*" out up upid w j rc m0 m1 bag
  bag=lat_${b}_$(date +%H%M%S)
  mkdir -p $LOUT || return 1
  jlog "== START lat_$b $(date +%H:%M:%S) 라티스 Pi 4: pode2 몸 P-1, 갈래 $b ${envs:-(기본 navfn)}" || return 1
  pode_ps ${SSH[pode2]} > $OUT/ps_before_lat_$b.txt; rc=$?
  [ $rc = 0 ] || { cat $OUT/ps_before_lat_$b.txt; echo "!!! pode2: 띄우지 않는다(pode_ps 끝 코드 $rc)"; return 1; }
  # 켜지는 시간: start.sh 바로 전에 로봇에서 planner_server가 active가 될 때까지 1 s 간격으로 본다(4절 4-2)
  RSH_T=200 rsh "SUPER=1 source env.sh > /dev/null 2>&1; t0=\$(date +%s); ok=0
    for i in \$(seq 120); do ros2 lifecycle get /pode2/planner_server 2> /dev/null | grep -q '^active' && { ok=1; break; }; sleep 1; done
    echo \"planner_active_s=\$(( \$(date +%s) - t0 )) ok=\$ok tries=\$i\"" > $LOUT/${b}_up.txt 2>&1 &
  upid=$!; sleep 2
  out=$(rsh "$envs ./start.sh pode2 0.12 0.10 1.5708" 2>&1); rc=$?; echo "$out"
  [ $rc = 0 ] || { kill $upid 2> /dev/null; jlog "== CELL lat_$b pode2 START=실패"; pode_down ${SSH[pode2]}; return 1; }
  LOG[pode2]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
  rsh "./bag_record.sh start pode2 $bag" || { jlog "== BAGFAIL lat_$b pode2 $bag"; wait $upid; pode_down ${SSH[pode2]}; return 1; }
  rsh "setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_lat_$b.csv --interval 1 \
    --match component_container --match pode_fsm > logs/cpu_lat_$b.log 2>&1 < /dev/null & echo \$! > logs/cpu_lat_$b.pid; sleep 2; kill -0 \$(cat logs/cpu_lat_$b.pid)" ||
    { echo "!!! CPU 기록을 켜지 못했다"; wait $upid; pode_down ${SSH[pode2]}; return 1; }
  jlog "== BAG lat_$b pode2 ~/nav2fleet_real/bags/$bag, CPU ~/nav2fleet_real/logs/cpu_lat_$b.csv" || return 1
  wait $upid; up=$(cat $LOUT/${b}_up.txt); echo "켜지는 시간: $up"
  pode_wait_idle pode2; w=$?
  pode_judge pode2 lat_$b P-1; j=$?
  jlog "== CELL lat_$b pode2 IDLE=$w JUDGE=$j" || { lat_cpu_stop $b; pode_down ${SSH[pode2]}; return 1; }
  # 그 갈래가 고른 값인지(4절 4-3)
  rsh "SUPER=1 source env.sh > /dev/null 2>&1; for p in GridBased.plugin GridBased.rotation_penalty GridBased.analytic_expansion_max_length GridBased.lattice_filepath; do
      echo \"\$p: \$(timeout 15 ros2 param get /pode2/planner_server \$p 2>&1 | tr '\n' ' ')\"; done
    echo \"footprint_padding: \$(timeout 15 ros2 param get /pode2/global_costmap/global_costmap footprint_padding 2>&1)\"" | tee $LOUT/${b}_params.txt
  m0=$(rsh 'ps -o rss= -p $(pgrep -f component_container | head -1)' | tr -d ' ')
  python3 $LR/tools/real_pode/plan_time.py --ns pode2 --repeat 20 --label $b --out $LOUT/$b.csv; rc=$?; echo $rc > $LOUT/$b.rc
  m1=$(rsh 'ps -o rss= -p $(pgrep -f component_container | head -1)' | tr -d ' ')
  echo "$b rss_kb_before=$m0 rss_kb_after=$m1 $up plan_time_rc=$rc" | tee $LOUT/${b}_mem.txt
  rsh "vcgencmd measure_temp; vcgencmd get_throttled" | tee -a $LOUT/${b}_mem.txt
  lat_cpu_stop $b
  timeout -k 2 60 scp -q ${SSH[pode2]}:"~/nav2fleet_real/logs/cpu_lat_$b.csv" $LOUT/ || echo "!!! CPU 기록을 가져오지 못했다"
  jlog "== LAT lat_$b plan_time_rc=$rc $up rss_kb=$m0/$m1" || return 1
  pode_down ${SSH[pode2]} || { echo "!!! pode2 내리기 확인 실패: 다음 갈래로 가지 않는다"; return 1; }
  [ $rc = 0 ] && [ $w = 0 ] && [ $j = 0 ] && grep -q 'ok=1' <<< "$up"
}
