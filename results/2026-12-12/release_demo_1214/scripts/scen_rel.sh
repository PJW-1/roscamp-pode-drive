#!/usr/bin/env bash
# R3: 팀 tools/sim/run_scenarios.sh를 release 빌드(src 안 install)에서 그대로 돈다. real_* 뺀 시나리오 전부 한 번.
# 원본 results/2026-12-11/team_dev_sync/scripts/scen.sh(경로만 바꿈). 시작 도메인 100(시나리오마다 하나씩), 동시 3.
#   scen_rel.sh [결과 폴더 이름(scen_release)] [시나리오 ...]   시나리오를 주면 그것만(실패한 것 기록용 다시 돌기)
NAME=${1:-scen_release}; shift
SRC=$HOME/gg_build/r1214/release/src
OUT=$HOME/gg_build/r1214/$NAME
case $NAME in scen_release|scen_release_rerun) ;; *) echo "bad name $NAME"; exit 2 ;; esac
n=$#
[ "$n" -gt 0 ] || n=$(find "$SRC/sim/fake_robots/scenarios" -maxdepth 1 -name '*.yaml' ! -name 'real_*' | wc -l)
# 도메인 100 ~ 100+n-1이 다른 창의 143 · 146 ~ 148에 닿지 않게(README 0절)
[ $((100 + n - 1)) -lt 143 ] || { echo "too many scenarios ($n): domains would reach 143"; exit 2; }
rm -rf "${OUT:?}"; mkdir -p "$OUT"
cd "$SRC" || exit 3
{ date -Is; echo "scenarios $n domains 100..$((100 + n - 1))"; free -m | head -2; } > "$OUT/env.txt"
if [ $# -gt 0 ]; then
  nice -n 10 bash tools/sim/run_scenarios.sh -j 3 -d 100 "$OUT/runs" -- "$@" > "$OUT/run.log" 2>&1
else
  nice -n 10 bash tools/sim/run_scenarios.sh -j 3 -d 100 "$OUT/runs" > "$OUT/run.log" 2>&1
fi
rc=$?
echo "rc=$rc" >> "$OUT/env.txt"
date -Is >> "$OUT/env.txt"
exit $rc
