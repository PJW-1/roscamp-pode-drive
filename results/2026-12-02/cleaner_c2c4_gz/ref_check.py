"""기준 판(11_ref_box, 12_ref_person) 확인. python3 ref_check.py <판 폴더>...
bag(/central/events, /pode3/sim/truth)과 ref_mover.jsonl로 pode3 CLEAN_* 사건 순서,
몸 발자국과 장애물의 최소 틈, 바깥 벽 최소 틈을 한 줄 JSON씩 낸다.
시간은 시뮬 시간: bag 기록 시각에서 truth header 시각과의 차(중앙값)를 빼 맞춘다.
"""
import bisect
import json
import math
import statistics
import sys
from pathlib import Path

import numpy as np

W = Path(__file__).resolve().parents[3]  # 작업 폴더(이 파일은 results/2026-12-02/cleaner_c2c4_gz/에 있다)
sys.path.insert(0, str(W / "results/2026-12-01/cleaner_fix_gz"))
import analyze as A  # noqa: E402

BOX_HALF = 0.06
CYL_R = 0.05
STRIDE = 5  # truth 표본 간격(틈 계산이 무겁다)


def check(run: Path) -> dict:
    bag = A.read_bag(run / "bag", ["/central/events", "/pode3/sim/truth"])
    truth = bag["/pode3/sim/truth"]
    res = {"run": run.name, "truth_n": len(truth)}
    if not truth:
        return res
    off = statistics.median(t - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) for t, m in truth)
    seq = [(round(t - off, 2), m.code, m.detail[:60]) for t, m in bag["/central/events"]
           if m.code.startswith("CLEAN") and m.source == "pode3"]
    res["clean_events"] = seq
    rows = []
    p = run / "ref_mover.jsonl"
    if p.exists():
        rows = [json.loads(ln) for ln in p.read_text(encoding="utf-8").splitlines() if ln.strip()]
    res["mover_events"] = [r for r in rows if r["ev"] != "pose"]
    poses = [r for r in rows if r["ev"] == "pose"]
    ts = [r["t"] for r in poses]
    obj_gap, obj_t, wall = None, None, (9.0, "")
    for i in range(0, len(truth), STRIDE):
        t, m = truth[i]
        ts_ = t - off
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        yaw = A.yaw_of(m.pose.pose.orientation)
        g, name = A.wall_gap(x, y, yaw)
        if g < wall[0]:
            wall = (g, name)
        if poses and ts[0] <= ts_ <= ts[-1] + 0.1:
            j = min(bisect.bisect_left(ts, ts_), len(poses) - 1)
            ox, oy = poses[j]["x"], poses[j]["y"]
            pts = np.array(A.body_pts(x, y, yaw, 0.003))
            if run.name.endswith("box"):
                d = A.rect_gap(pts, [ox - BOX_HALF, oy - BOX_HALF, ox + BOX_HALF, oy + BOX_HALF])
            else:
                d = float(np.hypot(pts[:, 0] - ox, pts[:, 1] - oy).min()) - CYL_R
            if obj_gap is None or d < obj_gap:
                obj_gap, obj_t = d, round(ts_, 2)
    res["obstacle_gap_min_m"] = None if obj_gap is None else round(obj_gap, 4)
    res["obstacle_gap_at_t"] = obj_t
    res["wall_gap_min_m"] = round(wall[0], 4)
    res["wall_gap_wall"] = wall[1]
    return res


if __name__ == "__main__":
    for r in sys.argv[1:]:
        print(json.dumps(check(Path(r)), ensure_ascii=False))
