#!/usr/bin/env bash
# 4 · 5단계: composition 끄고 노드별 재기 → 되돌리고 켬으로 다시 띄워 재기 → 정리
set -uo pipefail
source "$(dirname "$0")/common.sh"
cd "$KIT"; SUPER=1 source tools/real_pode/pc_env.sh > /dev/null || exit 1
START="NAV_CTL=a3g AISLE_FIRST=1 NO_JSP=1 DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3 ./start.sh $NS 0.64 0.10 1.5708"
restore() {
  rs "[ -f /tmp/perf1215/real_pode.launch.py.orig ] || exit 0
      cp /tmp/perf1215/real_pode.launch.py.orig real_pode.launch.py
      [ \"\$(md5sum < real_pode.launch.py)\" = \"\$(cat /tmp/perf1215/real_pode.md5)\" ] && echo '되돌림 md5 같음' || echo '되돌림 md5 다름'
      rm -f /tmp/perf1215/real_pode.launch.py.orig" 2>&1 | tee -a "$LOG"
}
trap restore EXIT
say "== composition 끔"
rs "./stop.sh" 2>&1 | tee -a "$LOG"
rs "cp real_pode.launch.py /tmp/perf1215/real_pode.launch.py.orig && md5sum < real_pode.launch.py > /tmp/perf1215/real_pode.md5
    sed -i 's/\"use_composition\": \"true\"/\"use_composition\": \"false\"/' real_pode.launch.py
    diff /tmp/perf1215/real_pode.launch.py.orig real_pode.launch.py" 2>&1 | tee -a "$LOG"
rs "$START" 2>&1 | tee -a "$LOG"
[ "${PIPESTATUS[0]}" = 0 ] || { say "start.sh 실패(끔)"; exit 1; }
wait_idle 240; ok=$?
restore
[ $ok = 0 ] || exit 1
rs "pgrep -af '[l]ib/nav2_|[c]omponent_container' | cut -c1-140" > "$RAW/nocomp_nodes.txt"
say "Nav2 프로세스 $(wc -l < "$RAW/nocomp_nodes.txt")개"
sleep 30
measure nocomp 150 "${MATCH[@]}" lib/nav2_
say "== composition 켬으로 다시"
rs "./stop.sh" 2>&1 | tee -a "$LOG"
rs "$START" 2>&1 | tee -a "$LOG"
wait_idle 180 || exit 1
sleep 30
measure comp2 90 "${MATCH[@]}"
say "== 정리"
rs "./stop.sh; ./bag_record.sh stop" 2>&1 | tee -a "$LOG"
cp=$(cat "$RAW/camera.pid"); kill -TERM "$cp" 2>/dev/null; sleep 3
say "카메라 PC ssh $cp: $(kill -0 "$cp" 2>/dev/null && echo 남음 || echo 내림), 로봇 gst: $(rs "pgrep -af [g]st-launch | cut -c1-80" || true)"
# 남았으면 그 pid만 내린다(이 판이 띄운 송출)
rs 'for p in $(pgrep -f "[g]st-launch-1.0 -v libcamerasrc"); do kill -TERM $p && echo "gst $p 내림"; done' 2>&1 | tee -a "$LOG"
rs "ls -t logs/launch_*.log | head -3" > "$RAW/launch_logs.txt"
for f in $(cat "$RAW/launch_logs.txt"); do scp -q "${SSH[@]}" "$R:nav2fleet_real/$f" "$D/robot/"; done
scp -q "${SSH[@]}" "$R:nav2fleet_real/logs/bag_$TAG.log" "$D/robot/"
scp -q -r "${SSH[@]}" "$R:nav2fleet_real/bags/$TAG" "$D/robot/"
say "bag: $(du -sh "$D/robot/$TAG" | cut -f1), $(ls "$D/robot/$TAG")"
rs "sudo -n rm -rf /tmp/perf1215; ls /tmp/perf1215 2>&1 | head -1; echo ros=\$(ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch|[g]st-launch')" 2>&1 | tee -a "$LOG"
tools/real_pode/transport_cleaner/md5_check.sh HEAD "$R" 2>&1 | tail -1 | tee -a "$LOG"
say "== c 끝(디스커버리 서버 $(cat "$RAW/ds.pid")는 따로 내림)"
