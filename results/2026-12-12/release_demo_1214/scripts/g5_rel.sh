#!/usr/bin/env bash
# R4: 수동 출고 헤드리스 판 하나(release 빌드). 원본 results/2026-12-11/team_dev_sync/scripts/g5.sh에서 빌드 · 결과 경로만 바꿈.
# 운영자 역할(manual_ship_driver.py) · 시나리오(g5/scenarios/ms_<경우>.yaml) · 판정(g5_check.py)은 12-11 것을 그대로 쓴다.
#   bash g5_rel.sh <take_full|lock|put_empty> <도메인> [판 번호]
CASE=$1 DOM=$2 RUN=${3:-1}
case $CASE in take_full|lock|put_empty) ;; *) echo "bad case $CASE"; exit 2 ;; esac
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
R=$(cd "$S/../../../2026-12-11/team_dev_sync" && pwd)
SRC=$HOME/gg_build/r1214/release/src
SC=$R/g5/scenarios/ms_$CASE.yaml
d=$HOME/gg_build/r1214/g5/$CASE-$RUN
rm -rf "${d:?}"; mkdir -p "$d"
cd "$SRC" || exit 9
tmo=$(sed -n 's/^timeout_s:[[:space:]]*\([0-9.]*\).*/\1/p' "$SC" | head -1)
spd=$(sed -n 's/^speed_factor:[[:space:]]*\([0-9.]*\).*/\1/p' "$SC" | head -1)
cap=$(awk -v t="${tmo:-900}" -v s="${spd:-1}" 'BEGIN{printf "%d", t/s + 180}')
FLEET_DOMAIN_ID=$DOM FLEET_LOCAL=1 source tools/net/net_ds.sh >/dev/null 2>&1 || exit 9
source install/setup.bash
{ date -Is; echo "case=$CASE dom=$DOM run=$RUN cap=$cap head=$(git rev-parse HEAD)"; } > "$d/env.txt"
setsid nice -n 10 timeout -k 5 $((cap + 30)) python3 -m service_bridge.tools.board_trips_stub > "$d/stub.log" 2>&1 &
stub=$!
setsid nice -n 10 timeout -k 5 $((cap + 30)) python3 "$R/scripts/manual_ship_driver.py" --case "$CASE" --delay 1.0 \
  --log "$d/driver.jsonl" > "$d/driver.log" 2>&1 &
drv=$!
setsid nice -n 10 timeout -k 10 "$cap" ros2 launch iponic_bringup pc.launch.py use_fake:=true bridge_stub:=false \
  scenario:="$SC" result_dir:="$d/result" > "$d/launch.log" 2>&1 &
launch=$!
wait "$launch"
for p in $launch $drv $stub; do kill -TERM -- -"$p" 2>/dev/null; done
sleep 1
for p in $launch $drv $stub; do kill -KILL -- -"$p" 2>/dev/null; done
v=$(grep -ho "scenario \(PASS\|FAIL\)[^\"]*" "$d/launch.log" | tail -1)
echo "$CASE-$RUN: ${v:-NO VERDICT}" > "$d/verdict.txt"
date -Is >> "$d/env.txt"
python3 "$R/scripts/g5_check.py" "$d" "$CASE" > "$d/check.json" 2> "$d/check.err"
echo "$CASE-$RUN g5_check rc=$?" >> "$d/verdict.txt"
