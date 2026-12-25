#!/usr/bin/env python3
"""where.py를 새 자리로 시험한다. 로봇 없이, ROS 없이 돈다: python3 where_cases.py
바탕은 12-02에 pode2가 경기장에 서 있을 때의 실물 스캔(records/scans_pode2_1202.json, 상자 없음)이다. 새 출발점 근처의 것에 상자 둘을 그려 넣는다.
맞게 놓으면 "맞음", 어긋나게 놓으면 "다름"과 옮길 거리가 나와야 한다"""
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "scripts"))
import where as w  # noqa: E402

BOXES = [tuple(map(float, b.split(","))) for b in next(
    ln for ln in (HERE.parent / "scripts/common.sh").read_text(encoding="utf-8").splitlines() if ln.startswith("BOXES=")).split('"')[1].split()]
SCANS = json.loads((HERE / "records/scans_pode2_1202.json").read_text(encoding="utf-8"))
# 이름, 상자 1 · 2를 옮긴 cm(없으면 None), 로봇을 옮긴 cm · 도, 라이다 거리 배율, 기대(None은 맞음, 아니면 다름이고 이 글이 나와야 한다)
CASES = [
    ("맞게 놓음", (0, 0), (0, 0), (0, 0, 0), 1.0, None),
    ("맞게 놓음, 라이다가 1.6 % 짧게 읽음", (0, 0), (0, 0), (0, 0, 0), 0.984, None),
    ("맞게 놓음, 라이다가 1.3 % 길게 읽음", (0, 0), (0, 0), (0, 0, 0), 1.013, None),
    ("로봇 1 cm · 2도 어긋남(봐주는 폭 안)", (0, 0), (0, 0), (1, 0, 2), 1.0, None),
    ("상자 2 동쪽 4 cm", (0, 0), (4, 0), (0, 0, 0), 1.0, "상자 2: 다름. 옮길 거리: 서쪽으로"),
    ("상자 2 서쪽 4 cm", (0, 0), (-4, 0), (0, 0, 0), 1.0, "상자 2: 다름. 옮길 거리: 동쪽으로"),
    ("상자 2 남쪽 5 cm", (0, 0), (0, -5), (0, 0, 0), 1.0, "상자 2: 다름. 옮길 거리: 북쪽으로"),
    ("상자 1 북쪽 4 cm", (0, 4), (0, 0), (0, 0, 0), 1.0, "상자 1: 다름. 옮길 거리: 남쪽으로"),
    ("상자 1 서쪽 5 · 북쪽 5 cm", (-5, 5), (0, 0), (0, 0, 0), 1.0, "상자 1: 다름. 옮길 거리: 동쪽으로"),
    ("상자 2 없음", (0, 0), None, (0, 0, 0), 1.0, "상자 2: 정한 자리 12 cm 안에 안 보인다"),
    ("상자 1 없음", None, (0, 0), (0, 0, 0), 1.0, "상자 1: 정한 자리 12 cm 안에 안 보인다"),
    ("로봇 서쪽 5 cm", (0, 0), (0, 0), (-5, 0, 0), 1.0, "로봇: 다름. 옮길 거리: 동쪽으로"),
    ("로봇 왼쪽으로 8도", (0, 0), (0, 0), (0, 0, 8), 1.0, "로봇: 다름. 옮길 거리: 오른쪽으로"),
]


def truth(name):
    """상자 없는 지도에 맞춘 이 스캔의 자세"""
    s = SCANS[name]
    r = np.array(s["ranges_mm"]) / 1000.0
    b = math.pi + s["angle_min"] + np.arange(len(r)) * s["angle_increment"]
    k = (r > 0.09) & (r < w.FAR - 0.1)
    return r, b, w.fit(w.load([]), r[k][::3], b[k][::3], tuple(s["amcl"]))


def one(job):
    name, (label, m1, m2, (rx, ry, rt), scale, want) = job
    r, b, (_, pose) = truth(name)
    r = np.where(r > 0, r, 99.0)
    ox, oy = pose[0] - 0.017 * math.cos(pose[2]), pose[1] - 0.017 * math.sin(pose[2])
    rng = np.random.default_rng(1)
    for box, m in zip(BOXES, (m1, m2), strict=True):
        if m is not None:
            hit = w.to_box(ox, oy, b + pose[2], [box[0] + m[0] / 100, box[1] + m[1] / 100, box[2] + m[0] / 100, box[3] + m[1] / 100], 0, 0)[0]
            r = np.minimum(r, np.where(np.isfinite(hit), hit * scale + rng.normal(0, 0.002, len(hit)), 99.0))
    k = (r > 0.09) & (r < w.FAR - 0.1)
    start = (pose[0] - rx / 100, pose[1] - ry / 100, pose[2] - math.radians(rt))
    lines, ok = w.report(r[k], b[k], start, BOXES)
    good = ok if want is None else not ok and any(want in ln for ln in lines)
    return good, f"{'통과' if good else '실패'}  {name}  {label}\n" + "\n".join("      " + ln for ln in lines)


if __name__ == "__main__":
    with ProcessPoolExecutor() as pool:
        got = list(pool.map(one, [("rl_a_229", c) for c in CASES]))
    print("\n".join(t for _, t in got))
    print(f"{sum(g for g, _ in got)}/{len(got)} 통과")
    sys.exit(0 if all(g for g, _ in got) else 1)
