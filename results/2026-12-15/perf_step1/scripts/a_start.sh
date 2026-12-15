#!/usr/bin/env bash
# 1단계: py-spy 설치 시도 → 디스커버리 서버 → bag → start.sh(시연 프로필) → IDLE → 카메라 → 서 있기 재기
set -uo pipefail
source "$(dirname "$0")/common.sh"
say "== 시작 $(cd $KIT && git rev-parse --short HEAD)"
rs "mkdir -p /tmp/perf1215; cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp; vcgencmd get_throttled; uptime; ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch'" 2>&1 | tee -a "$LOG"
say "py-spy 설치 시도(/tmp/perf1215/pyspy, 끝나면 지움)"
rs "python3 -m pip install -q --disable-pip-version-check --target /tmp/perf1215/pyspy py-spy > /tmp/perf1215/pip.log 2>&1; echo pip rc \$?; ls /tmp/perf1215/pyspy/bin/ 2>&1; /tmp/perf1215/pyspy/bin/py-spy --version 2>&1" 2>&1 | tee -a "$LOG"
cd "$KIT"
SUPER=1 source tools/real_pode/pc_env.sh > /dev/null || { say "pc_env 실패"; exit 1; }
[ "${ROS_DOMAIN_ID:-}" = 6 ] || { say "domain ${ROS_DOMAIN_ID:-?}"; exit 1; }
nohup tools/net/discovery_server.sh 0 > "$RAW/ds.log" 2>&1 < /dev/null & echo $! > "$RAW/ds.pid"; sleep 3
say "디스커버리 서버 pid $(cat "$RAW/ds.pid")"
rs "./bag_record.sh start $NS $TAG" 2>&1 | tee -a "$LOG"
rs "NAV_CTL=a3g AISLE_FIRST=1 NO_JSP=1 DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3 ./start.sh $NS 0.64 0.10 1.5708" 2>&1 | tee -a "$LOG"
[ "${PIPESTATUS[0]}" = 0 ] || { say "start.sh 실패"; exit 1; }
wait_idle 180 || exit 1
nohup ssh -tt "${SSH[@]}" "$R" 'bash -s -- 192.168.0.252 4002' < pode/pode_vision/scripts/camera_tx.sh > "$RAW/camera.log" 2>&1 & echo $! > "$RAW/camera.pid"
sleep 8; say "카메라 송출(PC ssh pid $(cat "$RAW/camera.pid")): $(rs "pgrep -af gst-launch | cut -c1-120")"
say "30 s 가라앉히기"; sleep 30
measure stand 150 "${MATCH[@]}"
say "== a 끝"
