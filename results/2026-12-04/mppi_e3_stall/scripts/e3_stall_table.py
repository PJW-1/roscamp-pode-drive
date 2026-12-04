"""E-3 목표 앞 10 s 멈춤을 구간 기록(legs/*.json)으로 판별 표로 낸다(기록용, 판정 없음).
  python3 e3_stall_table.py --root <원자료 sim> --cells S_oe3 G_oe3 ... --world <arena_v7.sdf> \
      --scen oe3=<oe3.yaml> e3_box=<e3_box.yaml> e3_side=<e3_side.yaml> --out <json>
- MPPI 구간만 본다. 멈춤 = 시작 위치에서 0.05 m 안에 10 s 넘게 머문 가장 긴 구간(stall_where.py와 같은 정의).
- 장애물: 월드 collision 상자 + 장면에서 켜진 서 있는 mover(속도 0). 몸 거리는 local_costmap 다각형 발자국으로 잰다.
"""
from __future__ import annotations

import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

MOVE_M = 0.05
STALL_S = 10.0
# local_costmap 발자국(nav2_params.yaml)
FOOT = [(0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049), (-0.071, 0.042),
        (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042), (-0.049, -0.049), (-0.029, -0.056),
        (0.029, -0.056), (0.036, -0.031), (0.040, -0.021)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def world_boxes(sdf):
    """월드 collision 상자 → [(이름, cx, cy, hx, hy)] (회전 없는 상자만)."""
    out = []
    for m in ET.parse(sdf).iter("model"):
        for c in m.iter("collision"):
            s = c.find("geometry/box/size")
            if s is None:
                continue
            p = [float(v) for v in (c.findtext("pose") or "0 0 0 0 0 0").split()]
            sx, sy, _ = [float(v) for v in s.text.split()]
            out.append((c.get("name"), p[0], p[1], sx / 2, sy / 2))
    return out


def scen_posts(path, scen):
    """장면에서 켜진 서 있는 mover → 상자 [(이름, cx, cy, hx, hy)] 또는 원 [(이름, cx, cy, r)]."""
    cfg = yaml.safe_load(Path(path).read_text())
    boxes, circles = [], []
    for name in (cfg.get("scenarios") or {}).get(scen) or []:
        mv = cfg["movers"][name]
        if mv.get("speed", 0) != 0 or len(mv["path"]) != 1:
            continue
        x, y = mv["path"][0]
        if mv["shape"] == "cylinder":
            circles.append((name, x, y, mv["size"][0]))
        else:
            boxes.append((name, x, y, mv["size"][0] / 2, mv["size"][1] / 2))
    return boxes, circles


def pt_obst(x, y, boxes, circles):
    """점에서 가장 가까운 장애물까지 거리와 이름."""
    best = (1e9, "")
    for n, cx, cy, hx, hy in boxes:
        d = math.hypot(max(abs(x - cx) - hx, 0.0), max(abs(y - cy) - hy, 0.0))
        best = min(best, (d, n))
    for n, cx, cy, r in circles:
        best = min(best, (max(math.hypot(x - cx, y - cy) - r, 0.0), n))
    return best


def foot_pts(x, y, th, step=0.002):
    """발자국 둘레 점(map 틀)."""
    c, s = math.cos(th), math.sin(th)
    out = []
    for (ax, ay), (bx, by) in zip(FOOT, FOOT[1:] + FOOT[:1]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for k in range(n):
            px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
            out.append((x + c * px - s * py, y + s * px + c * py))
    return out


def body_obst(x, y, th, boxes, circles):
    return min(pt_obst(px, py, boxes, circles) for px, py in foot_pts(x, y, th))


def longest_still(tr):
    """tr [(t, x, y, yaw)] → (i, j) 시작 위치에서 MOVE_M 안에 머문 가장 긴 구간."""
    best = (0, 0)
    for i in range(len(tr)):
        j = i
        while j + 1 < len(tr) and math.hypot(tr[j + 1][1] - tr[i][1], tr[j + 1][2] - tr[i][2]) < MOVE_M:
            j += 1
        if tr[j][0] - tr[i][0] > tr[best[1]][0] - tr[best[0]][0]:
            best = (i, j)
    return best


def first_below(tr, g, r):
    """목표까지 처음 r 안에 든 표본 번호(없으면 None)."""
    for k, q in enumerate(tr):
        if math.hypot(q[1] - g[0], q[2] - g[1]) < r:
            return k
    return None


def leg_row(d, boxes, circles):
    g = (d["goal"]["x"], d["goal"]["y"], math.radians(d["goal"]["yaw_deg"]))
    t0 = d["t_start"]
    tr = d["truth"]
    thin = tr[::max(1, len(tr) // 600)]
    i, j = longest_still(thin)
    still_s = thin[j][0] - thin[i][0]
    mid = thin[(i + j) // 2]
    row = {"leg": d["leg"], "controller": d["controller"], "repeat": d["repeat"], "status": d["status"],
           "time_s": round(d["t_end"] - t0, 2), "still_s": round(still_s, 2), "stall": still_s > STALL_S}
    # 0.25 m(GoalAngle · PathAlign · PathAngle · PreferForward 경계)에 처음 든 때의 자세
    k = first_below(tr, g, 0.25)
    if k is not None:
        q = tr[k]
        row["at025_bearing_body"] = round(wrap(math.atan2(g[1] - q[2], g[0] - q[1]) - q[3]), 3)
        row["at025_yaw_err"] = round(wrap(q[3] - g[2]), 3)
        row["at025_lat_m"] = round(-math.sin(g[2]) * (q[1] - g[0]) + math.cos(g[2]) * (q[2] - g[1]), 3)
        row["at025_xyyaw"] = [round(q[1], 4), round(q[2], 4), round(q[3], 4)]
        prev = [c for c in d["cmd"] if c[0] <= q[0]]
        row["at025_cmd"] = [round(prev[-1][1], 4), round(prev[-1][2], 4)] if prev else [0.0, 0.0]
        row["goal_xyyaw"] = [g[0], g[1], round(g[2], 4)]
    # 목표까지 0.15 · 0.12 · 0.10 m에 처음 든 때의 명령 vx(감속 모양 비교)
    for rr in (0.15, 0.12, 0.10):
        kk = first_below(tr, g, rr)
        if kk is not None:
            prev = [c for c in d["cmd"] if c[0] <= tr[kk][0]]
            row[f"vx_at_{int(rr * 100):03d}"] = round(prev[-1][1], 4) if prev else None
    # 0.06 ~ 0.20 m 띠에 머문 시간
    band = [q for q in tr if 0.06 <= math.hypot(q[1] - g[0], q[2] - g[1]) <= 0.20]
    row["band_s"] = round(sum(b[0] - a[0] for a, b in zip(tr, tr[1:])
                              if 0.06 <= math.hypot(a[1] - g[0], a[2] - g[1]) <= 0.20), 2) if band else 0.0
    if row["stall"]:
        x, y, th = mid[1], mid[2], mid[3]
        dg = math.hypot(x - g[0], y - g[1])
        cen = pt_obst(x, y, boxes, circles)
        body = body_obst(x, y, th, boxes, circles)
        goal_ob = pt_obst(g[0], g[1], boxes, circles)
        goal_body = body_obst(g[0], g[1], g[2], boxes, circles)
        a, b = thin[i][0], thin[j][0]
        c = [q for q in d["cmd"] if a <= q[0] <= b]
        n = max(1, len(c))
        # 멈춤 뒤 3 s 명령 최대(꺼져 가는지)
        tail = [q for q in c if q[0] >= b - 3.0]
        after = [q for q in d["cmd"] if q[0] > b and abs(q[1]) > 0.03]
        row.update({
            "still_start_s": round(a - t0, 2), "x": round(x, 3), "y": round(y, 3), "yaw": round(th, 3),
            "goal_m": round(dg, 3),
            "goal_bearing_body": round(wrap(math.atan2(g[1] - y, g[0] - x) - th), 3),
            "yaw_err": round(wrap(th - g[2]), 3),
            "along_m": round(math.cos(g[2]) * (g[0] - x) + math.sin(g[2]) * (g[1] - y), 3),
            "lat_m": round(-math.sin(g[2]) * (x - g[0]) + math.cos(g[2]) * (y - g[1]), 3),
            "center_obst_m": round(cen[0], 3), "center_obst": cen[1],
            "body_obst_m": round(body[0], 3), "body_obst": body[1],
            "shelf5_center_m": round(pt_obst(x, y, [bx for bx in boxes if bx[0] == "shelf_5"], [])[0], 3),
            "shelf2_center_m": round(pt_obst(x, y, [bx for bx in boxes if bx[0] == "shelf_2"], [])[0], 3),
            "goal_center_obst_m": round(goal_ob[0], 3), "goal_obst": goal_ob[1],
            "goal_body_obst_m": round(goal_body[0], 3),
            "cmd_n": len(c), "vx_mean": round(sum(q[1] for q in c) / n, 4),
            "vx_abs": round(sum(abs(q[1]) for q in c) / n, 4), "w_abs": round(sum(abs(q[2]) for q in c) / n, 4),
            "vx_small_frac": round(sum(abs(q[1]) < 0.005 for q in c) / n, 3),
            "vx_pos": sum(q[1] > 0 for q in c), "vx_neg": sum(q[1] < 0 for q in c),
            "tail3_vx_absmax": round(max((abs(q[1]) for q in tail), default=0.0), 4),
            "tail3_w_absmax": round(max((abs(q[2]) for q in tail), default=0.0), 4),
            "resume_after_s": round(after[0][0] - b, 2) if after else None,
        })
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--cells", nargs="+", required=True)
    ap.add_argument("--world", required=True)
    ap.add_argument("--scen", nargs="+", default=[])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    scen_cfg = dict(s.split("=", 1) for s in a.scen)
    wb = world_boxes(a.world)
    rows = []
    for cell in a.cells:
        for f in sorted((Path(a.root) / cell / "legs").glob("*.json")):
            d = json.loads(f.read_text())
            if "MPPI" not in d["controller"]:
                continue
            pb, pc = scen_posts(scen_cfg[d["scenario"]], d["scenario"]) if d["scenario"] in scen_cfg else ([], [])
            r = leg_row(d, wb + pb, pc)
            r["cell"] = cell
            r["scenario"] = d["scenario"]
            r["t_start"] = d["t_start"]
            rows.append(r)
    Path(a.out).write_text(json.dumps(rows, indent=1, ensure_ascii=False))
    st = [r for r in rows if r["stall"]]
    print(f"MPPI 구간 {len(rows)}, 10 s 넘는 멈춤 {len(st)}")
    keys = ["cell", "controller", "leg", "repeat", "goal_m", "along_m", "lat_m", "goal_bearing_body", "yaw_err",
            "still_s", "vx_mean", "vx_abs", "w_abs", "vx_pos", "vx_neg", "tail3_vx_absmax", "center_obst_m",
            "center_obst", "body_obst_m", "body_obst", "shelf5_center_m", "shelf2_center_m", "goal_center_obst_m",
            "goal_body_obst_m", "resume_after_s", "status"]
    print("\t".join(keys))
    for r in st:
        print("\t".join(str(r.get(k)) for k in keys))


if __name__ == "__main__":
    main()
