"""12-01 2단계 기준 2·3 미달 원인 나누기와 가장자리 마치는 다리 셈. python3 cause.py <판 폴더>...

판 폴더마다 한 줄 JSON을 낸다. 판정 숫자는 ../cleaner_fix_gz/analyze.py(11.2 기준)와 같은 표본을 쓴다.
- edge_end: fleet_record.jsonl의 가장자리 다리 셈(마치는 다리 clean_edge_end, 물러나기, 두 번 센 다리)
- c2: 가장자리 다리 표본(analyze.py와 같은 거르기)을 다리·구간(dip, 모퉁이, 곧은 벽)으로 나눈 2~4 cm 밖 수
- c3: 먼 줄(몸 중심–바깥 벽 > 0.2 m)에서 applied_shift ≠ 0인 표본을 FollowWall이 잡은 벽으로 나눈 수
"""
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cleaner_fix_gz"))
import analyze as A  # noqa: E402  (같은 표본·같은 지도)

OFFSET = 0.086  # 가장자리 선: 몸 반폭 0.056 + edge_gap 0.03 (MoveCmd 경로의 선 위 꼭짓점 y=0.086과 같음)
DIP_M = 0.08    # edge_dip_m: 재연결 점에서 선으로 비스듬히 들어가고 나오는 길이
CORNER_M = 0.15  # 선이 꺾이는 꼭짓점에서 이 거리(선을 따라) 안이면 모퉁이 근처
# 남쪽 벽에 붙은 칸막이(sim_shelves 중 바깥 벽에 닿은 것)와 떨어진 진열대
STUBS = [r for r in A.SHELVES if r[1] <= A.Y0 + 1e-9 or r[3] >= A.Y1 - 1e-9
         or r[0] <= A.X0 + 1e-9 or r[2] >= A.X1 - 1e-9]
FREE_SHELVES = [r for r in A.SHELVES if r not in STUBS]


def records(run: Path):
    out = []
    with open(run / "fleet_record.jsonl", encoding="utf-8") as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def edge_end_counts(rec):
    """가장자리 다리 셈: 관제 기록(fleet_record.jsonl)의 사건과 MoveCmd."""
    ev = [r for r in rec if r.get("out") == "EventOut" and r.get("robot") == "pode3"]
    mv = [r for r in rec if r.get("out") == "MoveCmd" and r.get("robot") == "pode3"]
    done = [r["detail"] for r in ev if r["code"] == "CLEAN_EDGE_LEG_DONE"]
    per_leg = Counter(d.split(" ")[1] for d in done)
    return {
        "movecmd_targets": dict(Counter(r["target_id"] for r in mv if r["target_id"].startswith("clean_edge"))),
        "sent_edge_end": sum(r["code"] == "CLEAN_SENT" and "to clean_edge_end" in r["detail"] for r in ev),
        "sent_edge_back": sum(r["code"] == "CLEAN_SENT" and "to clean_edge_back" in r["detail"] for r in ev),
        "edge_back_events": [r["detail"][:120] for r in ev if r["code"] == "CLEAN_EDGE_BACK"],
        "yield_events": [r["detail"][:120] for r in ev if r["code"] == "CLEAN_YIELD"],
        "edge_leg_done": done,
        "edge_leg_done_twice": sorted(k for k, n in per_leg.items() if n > 1),
        "edge_done_line": [r["detail"] for r in ev if r["code"] == "CLEAN_EDGE_DONE"],
        "edge_deferred": [r["detail"][:120] for r in ev if r["code"] in ("CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED")
                          and r["detail"].startswith("edge")],
    }


def edge_paths(rec):
    """CLEAN_SENT edge 사건마다 바로 앞 pode3 MoveCmd의 경로와 target(기록 차례 그대로)."""
    out, last = [], None
    for r in rec:
        if r.get("robot") != "pode3":
            continue
        if r.get("out") == "MoveCmd":
            last = r
        elif r.get("out") == "EventOut" and r["code"] == "CLEAN_SENT" and r["detail"].startswith("edge "):
            out.append((last["target_id"], [(p[0], p[1]) for p in last["path"]]))
    return out


def online(path):
    """경로에서 가장자리 선 위 꼭짓점(바깥 벽에서 OFFSET ± 3 mm)."""
    return [p for p in path if abs(A.centre_wall(*p) - OFFSET) < 0.003]


def proj(poly, p):
    """꺾은선 위 투영: (선을 따른 위치 s, 거리, 전체 길이)."""
    best, s0 = None, 0.0
    for a, b in zip(poly, poly[1:]):
        L = math.dist(a, b)
        t = 0.0 if L < 1e-9 else max(0.0, min(1.0, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / L ** 2))
        q = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        d = math.dist(p, q)
        if best is None or d < best[1]:
            best = (s0 + t * L, d)
        s0 += L
    return best[0], best[1], s0


def turn_positions(poly):
    """선이 45도 넘게 꺾이는 안쪽 꼭짓점의 선 위 위치."""
    out, s = [], 0.0
    for a, b, c in zip(poly, poly[1:], poly[2:]):
        s += math.dist(a, b)
        h1, h2 = math.atan2(b[1] - a[1], b[0] - a[0]), math.atan2(c[1] - b[1], c[0] - b[0])
        if abs(math.remainder(h2 - h1, 2 * math.pi)) > math.radians(45):
            out.append(s)
    return out


def segment(p, poly):
    if len(poly) < 2:
        return "no_line"
    s, d, L = proj(poly, p)
    if s < DIP_M or s > L - DIP_M:
        return "dip"  # 선 위 첫·끝 꼭짓점에서 DIP_M 안(재연결 점에서 비스듬히 들어가고 나오는 곳)
    if any(abs(s - t) < CORNER_M for t in turn_positions(poly)):
        return "corner"
    return "straight"


def c2(run, bag, legs, paths, truth, fw, amcl):
    """가장자리 다리 표본(analyze.py와 같은 거르기)의 구간별 2~4 cm 안팎."""
    fwt = np.array([t for t, _ in fw]) if fw else np.array([])
    at = np.array([t for t, _ in amcl]) if amcl else np.array([])
    rows = defaultdict(lambda: {"n": 0, "in": 0, "lt2": 0, "gt4": 0})
    low = []
    edge_legs = [lg for lg in legs if lg[0] == "edge"]
    for i, (_, name, a, b) in enumerate(edge_legs):
        target, path = paths[i] if i < len(paths) else ("?", [])
        poly = online(path)
        for t, x, y, yaw in truth:
            if not a <= t <= b:
                continue
            gap, wall = A.wall_gap(x, y, yaw)
            along = yaw if wall in ("S", "N") else yaw - math.pi / 2
            if not (A.centre_wall(x, y) < 0.12 and abs(math.sin(along)) < math.sin(math.radians(15))):
                continue
            seg = segment((x, y), poly)
            key = f"{name}|{target}|{seg}|{wall}"
            r = rows[key]
            r["n"] += 1
            r["in"] += 0.02 <= gap <= 0.04
            r["lt2"] += gap < 0.02
            r["gt4"] += gap > 0.04
            if gap < 0.02 or gap > 0.04:
                k = int(np.searchsorted(fwt, t)) - 1 if len(fwt) else -1
                m = fw[k][1] if k >= 0 and t - fw[k][0] < 0.2 else None
                j = int(np.searchsorted(at, t)) - 1 if len(at) else -1
                ap = amcl[j][1].pose.pose.position if j >= 0 else None
                # 경로(MoveCmd 전체)에서 몸 중심까지 거리: 따라가기 오차(참 자세 기준)
                dev = proj(path, (x, y))[1] if len(path) > 1 else None
                low.append({"t": round(t - truth[0][0], 2), "leg": name, "target": target, "seg": seg, "wall": wall,
                            "x": round(x, 3), "y": round(y, 3), "yaw_deg": round(math.degrees(yaw), 1),
                            "gap_mm": round(gap * 1000, 1),
                            "centre_wall_mm": round(A.centre_wall(x, y) * 1000, 1),
                            "amcl_minus_truth_mm": None if ap is None else
                            [round((ap.x - x) * 1000, 1), round((ap.y - y) * 1000, 1)],
                            "path_dev_mm": None if dev is None else round(dev * 1000, 1),
                            "fw": None if m is None else {"seen": m.wall_seen, "side": m.side,
                                                          "exp": round(m.expected_dist, 3), "meas": round(m.measured_dist, 3),
                                                          "shift": round(m.applied_shift, 4)}})
    by_seg = defaultdict(lambda: {"n": 0, "in": 0, "lt2": 0, "gt4": 0})
    for key, r in rows.items():
        for k in r:
            by_seg[key.split("|")[2]][k] += r[k]
    return {"rows": dict(rows), "by_seg": dict(by_seg), "out_samples": low}


def wall_of(px, py):
    """세계 점에서 가장 가까운 것: 바깥 벽 이름, 칸막이, 진열대와 그 거리(m)."""
    cands = {"S": py - A.Y0, "N": A.Y1 - py, "W": px - A.X0, "E": A.X1 - px}
    for i, r in enumerate(STUBS):
        cands[f"stub{i}@x{r[0]:.2f}"] = A.rect_gap(np.array([[px, py]]), r)
    for i, r in enumerate(FREE_SHELVES):
        cands[f"shelf{i}"] = A.rect_gap(np.array([[px, py]]), r)
    name = min(cands, key=lambda k: abs(cands[k]))
    return name, cands[name]


def ray_hits_shelf(x, y, dx, dy, reach=2.5, step=0.002):
    """(x, y)에서 (dx, dy) 쪽 광선이 바깥 벽 전에 sim_shelves 사각형(칸막이 포함)에 닿는가.
    isOuterWall(몸 중심에서 지도 벽 법선 쪽 광선 하나)을 참 자세·sim_shelves로 흉내 낸다."""
    n = math.hypot(dx, dy)
    dx, dy = dx / n, dy / n
    for i in range(1, int(reach / step)):
        px, py = x + dx * i * step, y + dy * i * step
        if not (A.X0 < px < A.X1 and A.Y0 < py < A.Y1):
            return None
        for r in A.SHELVES:
            if r[0] <= px <= r[2] and r[1] <= py <= r[3]:
                return f"{r[0]:.2f},{r[1]:.2f}"
    return None


def c3(legs, truth, fw, amcl):
    tt = np.array([a[0] for a in truth])
    at = np.array([t for t, _ in amcl]) if amcl else np.array([])
    n, nz, rows = 0, 0, []
    for kind, name, a, b in legs:
        if kind != "line":
            continue
        for t, m in A.within(fw, a, b):
            k = int(np.searchsorted(tt, t)) - 1
            if k < 0:
                continue
            _, x, y, yaw = truth[k]
            if A.centre_wall(x, y) <= 0.2:
                continue
            n += 1
            if abs(m.applied_shift) <= 1e-6:
                continue
            nz += 1
            c, s = math.cos(yaw), math.sin(yaw)
            mx = (m.line_start.x + m.line_end.x) / 2
            my = (m.line_start.y + m.line_end.y) / 2
            wx, wy = x + c * mx - s * my, y + s * mx + c * my
            feat, fd = wall_of(wx, wy)
            # 몸 기준 맞춘 직선의 수선 발(몸 중심 → 직선) 방향 = 벽 쪽 법선, 세계 방향으로
            ex, ey = m.line_end.x - m.line_start.x, m.line_end.y - m.line_start.y
            L2 = ex * ex + ey * ey or 1e-12
            u = -(m.line_start.x * ex + m.line_start.y * ey) / L2
            fx, fy = m.line_start.x + u * ex, m.line_start.y + u * ey
            ray = ray_hits_shelf(x, y, c * fx - s * fy, s * fx + c * fy)
            j = int(np.searchsorted(at, t)) - 1 if len(at) else -1
            ap = amcl[j][1].pose.pose.position if j >= 0 else None
            rows.append({"t": round(t - truth[0][0], 2), "leg": name, "x": round(x, 3), "y": round(y, 3),
                         "yaw_deg": round(math.degrees(yaw), 1), "centre_wall": round(A.centre_wall(x, y), 3),
                         "amcl_centre_wall": None if ap is None else round(A.centre_wall(ap.x, ap.y), 3),
                         "side": m.side, "exp": round(m.expected_dist, 3), "meas": round(m.measured_dist, 3),
                         "shift": round(m.applied_shift, 4), "fit_points": m.fit_points,
                         "line_mid_world": [round(wx, 3), round(wy, 3)], "feature": feat,
                         "feature_dist_m": round(fd, 3), "centre_ray_shelf": ray})
    by_feat = Counter(r["feature"] for r in rows)
    ray_count = Counter("ray_misses_shelf" if r["centre_ray_shelf"] is None else "ray_hits_shelf"
                        for r in rows if not r["feature"] in ("S", "N", "W", "E"))
    by_leg = Counter(r["leg"] for r in rows)
    exp_bins = Counter(f"{math.floor(r['exp'] * 50) / 50:.2f}" for r in rows)  # 2 cm 칸
    # 이어진 표본 묶음(같은 다리, 0.2 s 안): 몇 번 생겼는지
    episodes, last = [], None
    for r in rows:
        if last is None or r["leg"] != last["leg"] or r["t"] - last["t"] > 0.2:
            episodes.append({"leg": r["leg"], "t0": r["t"], "n": 0, "feature": r["feature"],
                             "x": r["x"], "y": r["y"], "side": r["side"], "exp": r["exp"]})
        episodes[-1]["n"] += 1
        last = r
    return {"samples": n, "nonzero": nz, "frac": round(nz / n, 4) if n else None,
            "by_feature": dict(by_feat), "shelf_rows_centre_ray": dict(ray_count), "by_leg": dict(by_leg), "by_expected_dist_2cm": dict(sorted(exp_bins.items())),
            "episodes": episodes}


def contacts(legs, truth, limit=0.005):
    """바깥 벽 몸 틈이 limit 밑인 참 자세 표본을 묶어(0.3 s 안이면 한 묶음): 다리, 벽, 자리, 최소 틈.
    다리 밖(CLEAN_SENT 다리 끝 뒤, 예: 집 자리 이동이나 주차)이면 "none"."""
    out, last_t = [], None
    for t, x, y, yaw in truth:
        gap, wall = A.wall_gap(x, y, yaw)
        if gap >= limit:
            continue
        leg = next((n for _, n, a, b in reversed(legs) if a <= t <= b), "none")
        if last_t is None or t - last_t > 0.3 or out[-1]["leg"] != leg:
            out.append({"t0": round(t - truth[0][0], 2), "leg": leg, "wall": wall, "n": 0, "min_gap_mm": 1e9})
        e = out[-1]
        e["n"] += 1
        if gap * 1000 < e["min_gap_mm"]:
            e.update(min_gap_mm=round(gap * 1000, 1), x=round(x, 3), y=round(y, 3),
                     yaw_deg=round(math.degrees(yaw), 1))
        e["t1"] = round(t - truth[0][0], 2)
        last_t = t
    return out


def main(run: Path) -> dict:
    rec = records(run)
    topics = ["/central/events", "/pode3/FollowWall/state", "/pode3/sim/truth", "/pode3/amcl_pose"]
    bag = A.read_bag(run / "bag", topics)
    truth = [(t, m.pose.pose.position.x, m.pose.pose.position.y, A.yaw_of(m.pose.pose.orientation))
             for t, m in bag["/pode3/sim/truth"]]
    clean = [(t, m) for t, m in bag["/central/events"] if m.code.startswith("CLEAN")]
    legs = []
    for i, (t, m) in enumerate(clean):
        if m.code != "CLEAN_SENT":
            continue
        end = next((t2 for t2, m2 in clean[i + 1:] if m2.code in A.LEG_ENDS), t + 600)
        legs.append((m.detail.split(" ")[0], " ".join(m.detail.split(" ")[:2]), t, end))
    # 다리 이름에 target을 붙인다(마치는 다리 clean_edge_end, 물러나기 clean_edge_back를 가르려고)
    sent = [m for _, m in clean if m.code == "CLEAN_SENT"]
    named = [(k, f"{n} -> {m.detail.split(' to ')[1].split(',')[0]}" if " to " in m.detail else n, a, b)
             for (k, n, a, b), m in zip(legs, sent)]
    paths = edge_paths(rec)
    fw = bag["/pode3/FollowWall/state"]
    res = {"run": run.name, "edge_end": edge_end_counts(rec),
           "edge_legs_bag": sum(lg[0] == "edge" for lg in legs), "edge_paths_record": len(paths),
           "c2": c2(run, bag, legs, paths, truth, fw, bag["/pode3/amcl_pose"]),
           "wall_contacts_lt5mm": contacts(named, truth)}
    if fw:
        res["c3"] = c3(legs, truth, fw, bag["/pode3/amcl_pose"])
    return res


if __name__ == "__main__":
    for p in sys.argv[1:]:
        print(json.dumps(main(Path(p)), ensure_ascii=False))
