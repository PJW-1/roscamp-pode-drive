#!/usr/bin/env python3
"""R7 청소 칸 판정(README 0절 R7): Gazebo 청소 로봇 pode3 혼자, RPP, 가장자리 바퀴 켬, 모서리 원호 0.12.

    cleaner_judge.py --check <판 폴더>                    무효 판이면 까닭을 찍고 끝 코드 3(실행기가 다시 돈다)
    cleaner_judge.py <판 폴더> [--json <파일>] [--geom <geom.json>]
        끝 코드 0 합격, 4 불합격, 3 판정 못 함

판정(판 하나, 모두 True여야 합격):
  edge_4_of_4      fleet_record.jsonl의 첫 CLEAN_EDGE_DONE 설명이 정확히 "lap 1: 4/4 edge legs, skipped []"
  laps_end         CLEAN_LAPS_END가 있고 설명이 "1 laps done"으로 시작
  wall_gap_over_0  /pode3/sim/truth 표본마다 몸 발자국(fleet_core.coverage.FOOTPRINT) 둘레와 바깥 벽(지도 bounds) 최소 틈 > 0
  shelf_gap_over_0 같은 표본에서 시뮬 진열대(site.sim_shelves) 사각형과의 최소 틈 > 0(꼭짓점이 몸 안이면 0)
  참 자세 표본이 없거나(10개 미만) 진열대 목록이 비면 그 접촉 항목은 None(판정 못 함).
접촉 셈은 12-01 analyze.py(body_pts · rect_gap · corner_inside, 둘레 1 mm)와 12-10 analyze_gap4.py 236 ~ 262행 그대로이고,
gap4의 "진열대 중심에서 0.6 m 밖은 건너뜀"만 뺐다(긴 진열대 끝을 놓치지 않게, 더 엄격한 쪽).
기록만: 두 최소 틈과 그 시각 · 자세, CLEAN_STUCK 수, CLEAN_LAP_DONE 설명, 판 시간(관제 기록 시각, 시뮬 s), 벽시계 판 시간
(run_meta.txt의 launch exit 줄), 실시간 비(RTF).
무효(--check): fleet_record.jsonl 없음, run_meta.txt에 MEMSTOP, RTF 없음 또는 < 0.9. RTF는 참 자세 header 시각 차 /
bag 기록 시각 차(gap4 rtf_of)이고, 잴 수 없으면 fleet_check.json의 real_time_factor.
참 자세는 bag에서 한 번 읽어 판 폴더의 truth.csv(t_rec, stamp, x, y, yaw)에 둔다. truth.csv가 있으면 그것을 읽는다(시험용).
--geom: {"footprint": [[x, y], ...], "bounds": [x0, y0, x1, y1], "shelves": [[x0, y0, x1, y1], ...]}(시험용, 없으면 fleet_core v7).
"""
from __future__ import annotations

import csv
import json
import math
import re
import sys
from pathlib import Path

EDGE_WANT = "lap 1: 4/4 edge legs, skipped []"
LAPS_PREFIX = "1 laps done"
RTF_MIN = 0.9
MIN_TRUTH = 10
NS = "pode3"
CHUNK = 2000


# ---- 기하(12-01 analyze.py 그대로, 넘파이로 표본을 묶어 셈) ----
def perimeter(footprint, step=0.001):
    """몸 발자국 둘레를 step 간격으로(몸 좌표)."""
    out = []
    poly = list(footprint)
    for a, b in zip(poly, poly[1:] + poly[:1]):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return out


def place(np, local, xs, ys, yaws):
    """몸 좌표 점들(P x 2)을 표본마다(N) 세계 좌표로 -> N x P x 2."""
    c, s = np.cos(yaws)[:, None], np.sin(yaws)[:, None]
    px, py = local[:, 0][None, :], local[:, 1][None, :]
    return np.stack([xs[:, None] + c * px - s * py, ys[:, None] + s * px + c * py], axis=-1)


def rect_gap(np, pts, r):
    """점들(N x P x 2)과 사각형 [x0, y0, x1, y1]의 표본별 최소 거리(점이 안이면 0 이하) -> N."""
    x0, y0, x1, y1 = r
    px, py = pts[..., 0], pts[..., 1]
    dx = np.maximum(np.maximum(x0 - px, 0.0), px - x1)
    dy = np.maximum(np.maximum(y0 - py, 0.0), py - y1)
    inside = -np.minimum(np.minimum(px - x0, x1 - px), np.minimum(py - y0, y1 - py))
    d = np.where((dx > 0) | (dy > 0), np.hypot(dx, dy), inside)
    return d.min(axis=1)


def corner_inside(np, poly, r):
    """사각형 꼭짓점이 몸 다각형(N x V x 2) 안에 있으면 참 -> N."""
    x0, y0, x1, y1 = r
    ax, ay = poly[..., 0], poly[..., 1]
    bx, by = np.roll(ax, -1, axis=1), np.roll(ay, -1, axis=1)
    hit = np.zeros(poly.shape[0], dtype=bool)
    with np.errstate(divide="ignore", invalid="ignore"):
        for cx, cy in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
            cross = ((ay > cy) != (by > cy)) & (cx < ax + (cy - ay) * (bx - ax) / (by - ay))
            hit |= (cross.sum(axis=1) % 2) == 1
    return hit


def contact(truth, geom) -> dict:
    """참 자세 표본 [(t, x, y, yaw)] -> 바깥 벽 · 진열대 최소 틈과 그때."""
    import numpy as np
    foot = np.array(geom["footprint"], dtype=float)
    local = np.array(perimeter(geom["footprint"]), dtype=float)
    bx0, by0, bx1, by1 = geom["bounds"]
    shelves = [tuple(r) for r in geom["shelves"]]
    arr = np.array([(t, x, y, w) for t, x, y, w in truth], dtype=float).reshape(-1, 4)
    best_w = (math.inf, None)
    best_s = (math.inf, None)
    for i in range(0, len(arr), CHUNK):
        a = arr[i:i + CHUNK]
        pts = place(np, local, a[:, 1], a[:, 2], a[:, 3])
        wall = np.minimum(np.minimum(pts[..., 1] - by0, by1 - pts[..., 1]),
                          np.minimum(pts[..., 0] - bx0, bx1 - pts[..., 0])).min(axis=1)
        k = int(wall.argmin())
        if wall[k] < best_w[0]:
            best_w = (float(wall[k]), a[k].tolist())
        if shelves:
            poly = place(np, foot, a[:, 1], a[:, 2], a[:, 3])
            sg = np.full(len(a), np.inf)
            for r in shelves:
                g = rect_gap(np, pts, r)
                g = np.where(corner_inside(np, poly, r), np.minimum(g, 0.0), g)
                sg = np.minimum(sg, g)
            k = int(sg.argmin())
            if sg[k] < best_s[0]:
                best_s = (float(sg[k]), a[k].tolist())
    n = len(arr)
    return {"samples": n,
            "min_gap_outer_wall_m": best_w[0] if n else None, "wall_at": best_w[1],
            "min_gap_shelf_m": best_s[0] if n and shelves else None, "shelf_at": best_s[1]}


# ---- 입력 ----
def events(run: Path):
    p = run / "fleet_record.jsonl"
    if not p.is_file():
        return None
    out = []
    for line in p.read_text(encoding="utf-8", errors="replace").splitlines():
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if isinstance(r, dict) and r.get("out") == "EventOut":
            out.append(r)
    return out


def first_t(run: Path):
    p = run / "fleet_record.jsonl"
    for line in p.read_text(encoding="utf-8", errors="replace").splitlines() if p.is_file() else []:
        try:
            t = json.loads(line).get("t")
        except (ValueError, AttributeError):
            continue
        if isinstance(t, (int, float)):
            return t
    return None


def read_truth(run: Path):
    """[(t_rec, stamp, x, y, yaw)] 또는 None. truth.csv가 없으면 bag에서 읽어 만든다(rosbag2_py 필요)."""
    csv_path = run / "truth.csv"
    if not csv_path.is_file():
        bag = run / "bag"
        if not bag.exists():
            return None
        try:
            rows = truth_from_bag(bag)
        except Exception as exc:  # bag이 깨졌거나 ROS 환경이 없음
            (run / "truth.err").write_text(repr(exc), encoding="utf-8")
            return None
        with csv_path.open("w", encoding="utf-8", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_rec", "stamp", "x", "y", "yaw"])
            w.writerows(rows)
    with csv_path.open(encoding="utf-8") as f:
        return [tuple(float(r[k]) for k in ("t_rec", "stamp", "x", "y", "yaw")) for r in csv.DictReader(f)]


def truth_from_bag(bag: Path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    topic = f"/{NS}/sim/truth"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in types:
        return []
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    cls = get_message(types[topic])
    rows = []
    while reader.has_next():
        _, data, t = reader.read_next()
        m = deserialize_message(data, cls)
        pose = m.pose.pose if hasattr(m.pose, "pose") else m.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        rows.append((t * 1e-9, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, pose.position.x, pose.position.y, yaw))
    return rows


def rtf_of(truth, run: Path):
    if truth and len(truth) >= 2 and truth[-1][0] > truth[0][0]:
        return (truth[-1][1] - truth[0][1]) / (truth[-1][0] - truth[0][0])
    p = run / "fleet_check.json"
    try:
        return json.loads(p.read_text(encoding="utf-8")).get("real_time_factor") if p.is_file() else None
    except ValueError:
        return None


def default_geom() -> dict:
    from fleet_core.coverage import FOOTPRINT
    from fleet_core.fleet_map import load_fleet_map
    site = load_fleet_map("v7")
    return {"footprint": [list(p) for p in FOOTPRINT], "bounds": list(site.bounds()),
            "shelves": [list(r) for r in (getattr(site, "sim_shelves", None) or [])]}


# ---- 판정 ----
def invalid(run: Path) -> list[str]:
    why = []
    if not (run / "fleet_record.jsonl").is_file():
        why.append("no fleet_record.jsonl")
    meta = run / "run_meta.txt"
    if meta.is_file() and "MEMSTOP" in meta.read_text(encoding="utf-8", errors="replace"):
        why.append("MEMSTOP")
    rtf = rtf_of(read_truth(run), run)
    if rtf is None or rtf < RTF_MIN:
        why.append(f"real-time factor {rtf} (< {RTF_MIN} or missing)")
    return why


def judge(run: Path, geom: dict | None = None) -> dict:
    ev = events(run)
    out: dict = {"scene": "cleaner", "run": run.name, "items": {}, "record": {}}
    if ev is None:
        edge = laps = None
        edges, ends = [], []
    else:
        edges = [r.get("detail", "") for r in ev if r.get("code") == "CLEAN_EDGE_DONE"]
        ends = [r for r in ev if r.get("code") == "CLEAN_LAPS_END"]
        edge = bool(edges) and edges[0] == EDGE_WANT
        laps = any(str(r.get("detail", "")).startswith(LAPS_PREFIX) for r in ends)
    out["items"]["edge_4_of_4"] = edge
    out["items"]["laps_end"] = laps
    truth = read_truth(run)
    if truth is not None and len(truth) >= MIN_TRUTH:
        c = contact([(r[0], r[2], r[3], r[4]) for r in truth], geom or default_geom())
        w, s = c["min_gap_outer_wall_m"], c["min_gap_shelf_m"]
        out["items"]["wall_gap_over_0"] = None if w is None else w > 0
        out["items"]["shelf_gap_over_0"] = None if s is None else s > 0
        out["record"]["contact"] = c
    else:
        out["items"]["wall_gap_over_0"] = out["items"]["shelf_gap_over_0"] = None
        out["record"]["contact"] = {"samples": 0 if truth is None else len(truth)}
    t0 = first_t(run)
    t_end = ends[0].get("t") if ev and ends else None
    meta = (run / "run_meta.txt").read_text(encoding="utf-8", errors="replace") if (run / "run_meta.txt").is_file() else ""
    m = re.findall(r"launch exit (-?\d+) after (\d+)s", meta)
    out["record"].update({
        "clean_edge_done": edges, "clean_laps_end": [r.get("detail") for r in ends],
        "clean_lap_done": [r.get("detail") for r in (ev or []) if r.get("code") == "CLEAN_LAP_DONE"],
        "clean_stuck": sum(r.get("code") == "CLEAN_STUCK" for r in (ev or [])),
        "laps_end_after_s": None if t0 is None or t_end is None else round(t_end - t0, 1),
        "wall_s": int(m[-1][1]) if m else None, "launch_exit": int(m[-1][0]) if m else None,
        "rtf": rtf_of(truth, run)})
    vals = list(out["items"].values())
    out["verdict"] = "FAIL" if False in vals else "PASS" if all(v is True for v in vals) else "UNDETERMINED"
    return out


def main(argv: list[str]) -> int:
    if argv[0] == "--check":
        why = invalid(Path(argv[1]))
        print(json.dumps({"run": Path(argv[1]).name, "invalid": why}, ensure_ascii=False))
        return 3 if why else 0
    geom = json.loads(Path(argv[argv.index("--geom") + 1]).read_text(encoding="utf-8")) if "--geom" in argv else None
    r = judge(Path(argv[0]), geom)
    if "--json" in argv:
        Path(argv[argv.index("--json") + 1]).write_text(json.dumps(r, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(r, ensure_ascii=False))
    return {"PASS": 0, "FAIL": 4}.get(r["verdict"], 3)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
