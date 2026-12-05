#!/usr/bin/env bash
grep -n "MPPI_L1.*3\|repeat 3\|TIMEOUT\|TIMED\|ABORT\|reset\|replac" ~/gz_runs/aisle_off/h_block/bench.out | head -30
wc -l ~/gz_runs/aisle_*/*/bench.out
head -5 ~/gz_runs/aisle_on/runs.txt; cat ~/gz_runs/aisle_off/runs.txt | head
python3 - <<'PY'
import json,os
r=json.load(open(os.path.expanduser('~/gz_runs/aisle_off/legs/h_block_FollowPathMPPI_L1_3.json')))
print(r['status'], r['t_start'], r['t_end'], r['retried'], r['wall_s'])
t=[p for p in r['truth'] if r['t_start']<=p[0]<=r['t_end']]
for p in t[::125]: print(round(p[0]-r['t_start'],1), round(p[1],3), round(p[2],3))
print('last', round(t[-1][0]-r['t_start'],1), round(t[-1][1],3), round(t[-1][2],3))
PY
