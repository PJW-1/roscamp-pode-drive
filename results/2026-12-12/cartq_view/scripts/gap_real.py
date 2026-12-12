"""창 2 cleaner_judge.py의 contact()(시뮬 진열대 사각형 + 몸 발자국 둘레)로 참 자세의 벽 · 진열대 틈을 잰다(읽기만).
닿은 구간(틈 ≤ 0)의 시작 · 끝 시각과 그때 보낸 다리를 함께 적는다."""
import json, re, sys
from pathlib import Path
# 창 2 판정 도구(release_demo_1214/scripts/cleaner_judge.py, 브랜치 relkit-1214 worktree)를 쓴다
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts")
import cleaner_judge as cj
import numpy as np
geom = cj.default_geom()
print("shelves", geom.get("shelves"), "bounds", geom.get("bounds"))
for run in map(Path, sys.argv[1:]):
    truth = [(r[1], r[2], r[3], r[4]) for r in cj.truth_from_bag(run / "bag")]  # (t_rec, stamp, x, y, yaw) -> (sim t, x, y, yaw)
    c = cj.contact(truth, geom)
    evs = []
    for line in open(run / "fleet_record.jsonl"):
        m = re.search(r'"CLEAN_SENT"', line)
        if m:
            d = json.loads(line); evs.append((float(d["t"]), str(d.get("detail") or d.get("msg") or "").split(",")[0]))
    # 표본마다 진열대 틈(같은 함수로 하나씩)
    bad = []
    for k in range(0, len(truth), 3):
        ci = cj.contact(truth[k:k + 1], geom)
        s = ci["min_gap_shelf_m"]
        if s is not None and s <= 0.0:
            t = truth[k][0]
            leg = ""
            for te, l in evs:
                if te <= t: leg = l
            bad.append((round(t, 1), round(s, 4), leg, [round(v, 3) for v in truth[k][1:4]]))
    print(json.dumps({"run": str(run), "n": c["samples"], "min_wall": c["min_gap_outer_wall_m"], "wall_at": c["wall_at"],
                      "min_shelf": c["min_gap_shelf_m"], "shelf_at": c["shelf_at"], "touch_first": bad[:3], "touch_last": bad[-2:], "n_touch": len(bad)}))
