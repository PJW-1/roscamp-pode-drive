#!/usr/bin/env python3
"""우회를 보낸 때 청소 로봇의 전역 비용 지도(bag /pode3/global_costmap/costmap)에서 줄 앞이 막혀 있었는지 본다.
쓰는 법(WSL, ROS 환경): python3 bagcheck.py <판 폴더>  (곁의 detours_<판>.json이 먼저 있어야 한다)
보낸 시각 직전(header.stamp, 시뮬 시간) 지도에서 복귀점부터 줄 끝 쪽으로 LOOK m를 칸 간격으로 걸으며
  c100: 상자 자리(obstacles.yaml, 둘레 PAD) 안의 값 100(치명) 칸이 몸 반지름 안에 있는가(관제의 줄 앞 검사와 같은 셈)
  c99:  걷는 점이 놓인 칸 값이 99 이상(Nav2가 몸이 닿는다고 보는 inscribed)인가, 그 칸이 상자 자리 안인가
를 적고, 우회 뒤 실제로 멈춘 치명 칸(stop.hit) 둘레 3 cm에 그때 값 100 칸이 있었는지도 적는다."""
import json
import math
import re
import sys
from pathlib import Path

import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
LOOK, BODY, PAD, STEP = 0.20, 0.085, 0.03, 0.01
TOPIC = "/pode3/global_costmap/costmap"


def boxes(folder):
    y = (folder / "obstacles.yaml").read_text()
    sx, sy = [float(v) for v in re.search(r"size_m: \[([^,]+), ([^,]+),", y).groups()]
    return [(float(a) - sx / 2 - PAD, float(b) - sy / 2 - PAD, float(a) + sx / 2 + PAD, float(b) + sy / 2 + PAD)
            for _, a, b in re.findall(r"(\w+): \[([-\d.]+), ([-\d.]+)\]", y.split("boxes:")[1])]


def maps(folder):
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    reader.set_filter(rb.StorageFilter(topics=[TOPIC]))
    kind = get_message("nav_msgs/msg/OccupancyGrid")
    out = []
    while reader.has_next():
        _, raw, _ = reader.read_next()
        m = deserialize_message(raw, kind)
        i = m.info
        out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, i.resolution, i.origin.position.x,
                    i.origin.position.y, i.width, i.height, bytes(m.data) if not isinstance(m.data, bytes) else m.data))
    return out


def value(g, p):
    _, res, ox, oy, w, h, data = g
    i, j = math.floor((p[0] - ox) / res), math.floor((p[1] - oy) / res)
    if 0 <= i < w and 0 <= j < h:
        v = data[j * w + i]
        return v - 256 if v > 127 else v
    return None


def cells_near(g, p, r, least):
    _, res, ox, oy, w, h, data = g
    span = int(r / res) + 2
    ci, cj = math.floor((p[0] - ox) / res), math.floor((p[1] - oy) / res)
    for j in range(max(0, cj - span), min(h, cj + span + 1)):
        for i in range(max(0, ci - span), min(w, ci + span + 1)):
            v = data[j * w + i]
            v = v - 256 if v > 127 else v
            c = (ox + (i + 0.5) * res, oy + (j + 0.5) * res)
            if v >= least and math.dist(c, p) <= r + res / 2:
                yield c, v


def inside(bxs, c):
    return any(x0 <= c[0] <= x1 and y0 <= c[1] <= y1 for x0, y0, x1, y1 in bxs)


def main():
    folder = Path(sys.argv[1])
    bxs, gs = boxes(folder), maps(folder)
    print(folder.name, "costmaps", len(gs), "first", round(gs[0][0], 2), "last", round(gs[-1][0], 2))
    ds = json.loads((HERE / f"detours_{folder.name}.json").read_text(encoding="utf-8"))
    for d in ds:
        before = [g for g in gs if g[0] <= d["t"]]
        if not before:
            continue
        g = before[-1]
        a, b = d["back"], d["seg"][1]
        span = math.dist(a, b)
        u = ((b[0] - a[0]) / span, (b[1] - a[1]) / span) if span > 1e-9 else (0.0, 0.0)
        c100 = c99 = None
        for n in range(int(min(LOOK, span) / STEP) + 1):
            q = (a[0] + u[0] * n * STEP, a[1] + u[1] * n * STEP)
            if c100 is None:
                hit = next((c for c, _ in cells_near(g, q, BODY, 100) if inside(bxs, c)), None)
                if hit:
                    c100 = (round(n * STEP, 2), [round(hit[0], 3), round(hit[1], 3)])
            v = value(g, q)
            if c99 is None and v is not None and v >= 99:
                c99 = (round(n * STEP, 2), v, inside(bxs, q))
        d["bag_age_s"] = round(d["t"] - g[0], 2)
        d["bag_c100"], d["bag_c99"] = c100, c99
        if d.get("stop"):
            d["bag_stop_cell"] = any(True for _ in cells_near(g, d["stop"]["hit"], 0.03, 100))
    (HERE / f"bag_{folder.name}.json").write_text(json.dumps(ds, ensure_ascii=False, indent=1), encoding="utf-8")


main()
