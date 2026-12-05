#!/bin/bash
# 판마다: 첫 CLEAN_LAP_DONE과 같은 시각의 청소 사건, 첫 CLEAN_LAP_DONE 뒤 차례의 가장자리 · 후진 사건, V7 다시 보냄과 retry failed 시각
source /opt/ros/jazzy/setup.bash
source ~/gg_build/w5_tt75gz/install/setup.bash
python3 - "$@" <<'PY'
import sys
from pathlib import Path
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w5-tt75gz/results/2026-12-05/cleaner_static_v2_gz_rerun/scripts")
import analyze
R = Path.home() / "gz_runs/cleaner_v2_gz_rerun"
for n in sys.argv[1:]:
    bag = analyze.read_bag(R / n / "bag", ["/central/events", "/pode3/sim/truth"])
    pairs = [(t, analyze._stamp(m.header.stamp)) for t, m in bag["/pode3/sim/truth"]]
    clock = analyze.SimClock(pairs)
    ev = [(analyze._stamp(m.stamp) or clock(t), m.code, m.source, m.detail) for t, m in bag["/central/events"]]
    cl = [(i, e) for i, e in enumerate(ev) if e[2] == "pode3"]
    k = next((i for i, e in cl if e[1] == "CLEAN_LAP_DONE"), None)
    order_ok = all(ev[a][0] <= ev[b][0] for (a, _), (b, _) in zip(cl, cl[1:]))
    if k is None:
        print(n, "no LAP_DONE", "time order ok:", order_ok); continue
    tl = ev[k][0]
    same = [e[1] for i, e in cl if e[0] == tl and i != k]
    after = [(round(e[0], 2), e[1], e[3][:40]) for i, e in cl if i > k and (e[1] in ("CLEAN_EDGE_BACK", "CLEAN_LINE_DEFERRED", "CLEAN_EDGE_LEG_DONE") or (e[1] == "CLEAN_SENT" and e[3].startswith("edge")))]
    print(n, "lap_done", round(tl, 3), "same-time cleaner events", same, "edge/back after lap", after, "time order ok:", order_ok)
PY
