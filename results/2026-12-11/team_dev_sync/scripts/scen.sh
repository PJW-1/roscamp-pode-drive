#!/usr/bin/env bash
# G3: 팀 tools/sim/run_scenarios.sh를 합친 트리 빌드(src 안 install)에서 그대로 돈다. 기존 시나리오(real_* 뺀 전부) 한 번.
# 시작 도메인 100(-d 100, 시나리오마다 하나씩 100 ~ 110), 동시 3(-j 3, 기본값).
NAME=${1:-merged}
SRC=$HOME/gg_build/s1211/$NAME/src
OUT=$HOME/gg_build/s1211/scen_$NAME
rm -rf "${OUT:?}"; mkdir -p "$OUT"
cd "$SRC" || exit 3
{ date -Is; free -m | head -2; } > "$OUT/env.txt"
nice -n 10 bash tools/sim/run_scenarios.sh -j 3 -d 100 "$OUT/runs" > "$OUT/run.log" 2>&1
rc=$?
echo "rc=$rc" >> "$OUT/env.txt"
date -Is >> "$OUT/env.txt"
exit $rc
