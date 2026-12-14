#!/usr/bin/env bash
# dock_exit_replan(12-13) 헤드리스 확인. 무거운 실행 잠금 없이 nice로 돈다(12-11 사용자 지시, rel_headless.sh와 같음).
#   MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/dock-exit-1213/results/2026-12-13/dock_exit/scripts/dx_headless.sh <커밋>
# 차례: 앞 회귀 판정 보관 → 사본(git clone --shared) → 빌드(작업자 2, -j2, nice 10) → fleet_core · fake_robots 전체 시험
#   → R3 팀 시나리오(scen_rel.sh, run_scenarios.sh -j 3). 빌드는 ~/gg_build/r1214/release(Gazebo 큐 run_b.sh가 그대로 쓴다)
REL=$1
[ -n "$REL" ] || { echo "usage: dx_headless.sh <commit>"; exit 1; }
KIT=/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts
B=$HOME/gg_build/r1214
SRC=$B/release/src
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive/.git
exec 9> "$B/.rel_headless.lock"
flock -n 9 || { echo "another headless run holds $B"; exit 1; }
LOG=$B/dx_headless.log
log() { echo "$(date -Is) $*" | tee -a "$LOG"; }
log "start REL=$REL"
# 앞 회귀(d71384f17) 판정 보관(한 번만)
P=$B/prev_d71384f17
if [ ! -d "$P" ]; then
  mkdir -p "$P"
  cp -a "$B"/r2.json "$B"/r3.json "$B"/r3.out "$B"/r4.json "$B"/headless.out "$B"/rel_headless.log "$B"/rel_commit.txt "$P"/ 2>/dev/null
  cp -a "$B/scen_release" "$P/" 2>/dev/null
  cp -a "$B/release/out" "$P/release_out" 2>/dev/null
  log "saved previous verdicts to $P: $(ls "$P" | tr '\n' ' ')"
fi
case $SRC in "$HOME"/gg_build/r1214/release/src) rm -rf "$SRC" ;; *) exit 1 ;; esac
git clone -q --shared --no-checkout "$REPO" "$SRC" || { log "clone failed"; exit 1; }
git -C "$SRC" -c core.autocrlf=false checkout -q --detach "$REL" || { log "checkout failed"; exit 1; }
REL=$(git -C "$SRC" rev-parse HEAD)
log "src $REL"
# 빌드: full_tests_rel.sh build 그대로, colcon 작업자 2 · make -j2(다른 창 Gazebo 판 실시간 비율 보호)
D=$B/colcon_defaults_2.yaml
printf 'build:\n  parallel-workers: 2\n' > "$D"
COLCON_DEFAULTS_FILE=$D MAKEFLAGS=-j2 bash "$KIT/full_tests_rel.sh" build "$REL" > "$B/build.out" 2>&1; brc=$?
log "build rc=$brc $(head -1 "$B/release/out/summary.txt" 2>/dev/null)"
[ "$brc" = 0 ] || exit 4
# 시험: fleet_core · fake_robots 전체(full_tests_rel.sh의 run_py와 같은 명령, 도메인 39)
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1
source "$SRC/install/setup.bash"
export ROS_DOMAIN_ID=39 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
O=$B/release/out
for t in "fleet_core pc/fleet_core" "fake_robots sim/fake_robots"; do
  set -- $t
  (cd "$SRC/$2" && timeout -k 30 5400 nice -n 10 python3 -m pytest -q -p no:cacheprovider -o junit_family=xunit2 \
     "--junitxml=$O/$1.xml" test) > "$O/$1.log" 2>&1
  log "$1 rc=$? $(grep -E '(passed|failed|error|no tests ran)' "$O/$1.log" | tail -1)"
done
# R3 팀 시나리오
bash "$KIT/scen_rel.sh" scen_release > "$B/scen.out" 2>&1; log "R3 scen rc=$?"
python3 "$KIT/rel_judge.py" r3 "$B/scen_release" "$SRC" --json "$B/r3.json" > "$B/r3.out" 2>&1
log "R3 judge rc=$? $(head -c 400 "$B/r3.out")"
log end
