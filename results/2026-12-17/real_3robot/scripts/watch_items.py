#!/usr/bin/env python3
"""관제 기록에서 이번에 새로 켠 것을 센다(판정에 쓰지 않고 적기만 한다). judge.py가 부른다.

    python3 watch_items.py <fleet_TAG.jsonl>
"""
import datetime
import json
import math
import sys
from collections import Counter
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "pc/fleet_core"))
from fleet_core.fleet_map import SHARED, load_fleet_map  # noqa: E402
from fleet_core.fleet_map.keepout import in_keepout  # noqa: E402

CLEANER = "pode2"
SILENT_S, BESIDE_M, STILL_M = 10.0, 0.18, 0.02  # D15 판의 세는 법과 같다
# 출발 구간 밖에서 금지 구역 안을 이보다 길게 지나면 적는다. 줄여 적은 길이라 모서리가 깎여 전부터 10 cm까지 나온다(12-14 · 12-16 판)
CROSS_M, STEP_M = 0.15, 0.01


def hm(t):
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S")


def person_waits(records):
    """로봇이 사람 앞에서 선 일: [(로봇, 시작, 길이 s, 사람까지 m, 그 뒤 상태)]."""
    out, now = [], {}
    for r in records:
        if r.get("in") != "on_robot_state":
            continue
        a = r["args"]
        if a[4] == "BLOCKED" and len(a) > 9 and a[9] == "person":
            now.setdefault(a[0], (r["t"], math.dist(a[1:3], a[7:9])))
        elif a[0] in now:
            t0, d = now.pop(a[0])
            out.append((a[0], t0, r["t"] - t0, d, a[4]))
    return out + [(n, t0, math.nan, d, "기록 끝") for n, (t0, d) in now.items()]


def inside_after_leaving(points, inside):
    """길에서 출발 구간(처음 금지 구역을 벗어날 때까지)을 뺀 나머지 가운데 금지 구역 안 길이(m)."""
    total, left = 0.0, False
    for a, b in zip(points, points[1:], strict=False):
        n = max(1, math.ceil(math.dist(a, b) / STEP_M))
        for i in range(n):
            f = (i + 0.5) / n
            here = inside(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
            left |= not here
            total += math.dist(a, b) / n if here and left else 0.0
    return total


def silent_stops(records, spots):
    """청소 로봇이 쥘 수 없는 지점 곁에 사건 없이 SILENT_S 넘게 선 일: [(시작, 길이 s, 자리)]."""
    out, since, spot = [], None, None

    def close(t):
        if since is not None and t - since > SILENT_S and min(math.dist(spot, q) for q in spots) <= BESIDE_M:
            out.append((since, t - since, spot))
    for r in records:
        if r.get("out") == "EventOut" and r["robot"] == CLEANER:
            close(r["t"])
            since = None
            if r["code"] == "CLEAN_LAPS_END":
                return out
        elif r.get("in") == "on_robot_state" and r["args"][0] == CLEANER:
            at = tuple(r["args"][1:3])
            if since is None or math.dist(at, spot) > STILL_M:
                close(r["t"])
                since, spot = r["t"], at
    if since is not None:
        close(records[-1]["t"])
    return out


def notes(path):
    records = [json.loads(line) for line in open(path, encoding="utf-8")]
    site, codes = load_fleet_map("v7"), Counter()
    out = []
    waits = person_waits(records)
    out.append(f"사람 앞에서 기다림(비전): {len(waits)}번")
    out += [f"{hm(t)} {n}: {s:.1f} s, 사람까지 {d:.2f} m, 그 뒤 {then}" for n, t, s, d, then in waits]
    plans = [r for r in records if r.get("in") == "on_move_plan" and len(r["args"][3]) > 1]
    cross = [(r["t"], r["args"][0], inside_after_leaving(r["args"][3], lambda x, y: in_keepout(site, x, y))) for r in plans]
    cross = [c for c in cross if c[2] > CROSS_M]
    out.append(f"금지 구역을 가로지르는 Nav2 길(출발 구간 빼고 {CROSS_M * 100:.0f} cm 넘게): {len(cross)} / {len(plans)}")
    out += [f"{hm(t)} {n}: 금지 구역 안 {m * 100:.0f} cm" for t, n, m in cross]
    private = [site.node_pose(n) for n, q in site.nodes.items() if n not in getattr(site, "front_only", ())
               and (q.zone is None or site.zones[q.zone].kind != SHARED)]
    silent = silent_stops(records, private)
    out.append(f"청소 로봇 소리 없는 멈춤: {len(silent)}번")
    out += [f"{hm(t)} {s:.0f} s, 자리 ({x:.2f}, {y:.2f})" for t, s, (x, y) in silent]
    edge = []
    for r in records:
        if r.get("out") != "EventOut" or r["robot"] != CLEANER:
            continue
        codes[r["code"]] += 1
        if r["code"] == "CLEAN_EDGE_DONE" or (r["detail"].startswith("edge ") and r["code"] != "CLEAN_EDGE_LEG_DONE"):
            edge.append(f"{hm(r['t'])} {r['code']} {r['detail'][:110]}")
    out.append(f"가장자리: 끝낸 다리 {codes['CLEAN_EDGE_LEG_DONE']}, 끝낸 가장자리 바퀴 {codes['CLEAN_EDGE_DONE']}, "
               f"물러난 후진 {codes['CLEAN_EDGE_BACK']}")
    return out + edge


if __name__ == "__main__":
    print("\n".join(f"- {x}" for x in notes(sys.argv[1])))
