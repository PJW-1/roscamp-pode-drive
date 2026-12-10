"""참고 칸(3차 통로 카트 장면, NavFn) 기록만: RPP "collision ahead" 순간의 local costmap 치사 칸과 몸 거리.

판정에 쓰지 않는다. 발자국 다각형(odom 틀)을 몸 다각형에 맞춰 odom 자세를 구하고,
그때 참값 자세로 odom -> 세계 변환을 만들어 치사 칸을 세계 틀로 옮긴다.

  python3 ref_costmap.py [칸 폴더]   (기본: runs/e3q2_cart_aisle__navfn)
"""
import base64
import glob
import gzip
import json
import math
import re
import sys
from itertools import groupby
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

WARN = re.compile(r"\[WARN\] \[(\d+\.\d+)\] \[pode1\.controller_server\]: "
                  r"RegulatedPurePursuitController detected collision ahead")
LETHAL = 100  # OccupancyGrid 치사 값
SHELF_Y = 0.364  # 남쪽 진열대 아래 면


def read_text(path: str) -> str:
    return gzip.open(path, "rt").read() if path.endswith(".gz") else open(path).read()


def nearest(rows, t):
    return min(rows, key=lambda r: abs(r[0] - t))


def fit_pose(body, fp):
    """몸 다각형(base 틀)을 발자국(odom 틀)에 맞춘 odom 자세 (x, y, yaw)."""
    n = len(body)
    bx, by = sum(p[0] for p in body) / n, sum(p[1] for p in body) / n
    fx, fy = sum(p[0] for p in fp) / n, sum(p[1] for p in fp) / n
    sxx = sum((b[0] - bx) * (f[0] - fx) + (b[1] - by) * (f[1] - fy) for b, f in zip(body, fp, strict=True))
    sxy = sum((b[0] - bx) * (f[1] - fy) - (b[1] - by) * (f[0] - fx) for b, f in zip(body, fp, strict=True))
    th = math.atan2(sxy, sxx)
    c, s = math.cos(th), math.sin(th)
    return fx - (c * bx - s * by), fy - (s * bx + c * by), th


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2]


def apply(T, p):
    c, s = math.cos(T[2]), math.sin(T[2])
    return T[0] + c * p[0] - s * p[1], T[1] + s * p[0] + c * p[1]


def lethal_cells(cm, cx, cy, reach=0.3):
    _, _, ox, oy, res, w, h, data = cm
    raw = base64.b64decode(data)
    out = []
    for j in range(h):
        y0 = oy + j * res
        if abs(y0 - cy) > reach:
            continue
        for i in range(w):
            x0 = ox + i * res
            if abs(x0 - cx) <= reach and raw[j * w + i] == LETHAL:
                out.append([(x0, y0), (x0 + res, y0), (x0 + res, y0 + res), (x0, y0 + res)])
    return out


def route(points):
    ys = [p[1] for p in points if 0.80 <= p[0] <= 0.92]
    if not ys:
        return "-"
    return "통로(카트 옆)" if max(ys) < SHELF_Y else "가운데 통로(북쪽)"


def plan_hits(plan, start, cells, body, ahead=0.10):
    """계획을 따라 몸을 앞으로 옮길 때 치사 칸에 처음 걸리는 거리(m), 없으면 None."""
    pts = [p[:2] for p in plan]
    k0 = min(range(len(pts)), key=lambda k: math.dist(pts[k], start))
    s = 0.0
    for k in range(k0, len(pts) - 1):
        if k > k0:
            s += math.dist(pts[k - 1], pts[k])
        if s > ahead:
            return None
        yaw = math.atan2(pts[k + 1][1] - pts[k][1], pts[k + 1][0] - pts[k][0])
        shape = mv.to_world(body, pts[k][0], pts[k][1], yaw)
        if any(mv.poly_dist(shape, c) == 0.0 for c in cells):
            return s
    return None


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    cell = Path(argv[0]) if argv else HERE / "runs" / "e3q2_cart_aisle__navfn"
    cfg = mv.load(HERE / "scenes" / "e3q2_cart_aisle.yaml")
    body, statics = mt.footprint(), mt.arena_rects()
    logs = sorted(glob.glob(str(cell / "e3q2_cart_aisle" / "launch_*.out*")))
    warn = [float(m.group(1)) for f in logs for m in WARN.finditer(read_text(f))]
    print("| 판 | 결과 | 계획 길(첫 계획 → 끝) | 10 s 멈춤 | collision ahead 줄 | 멈춘 자리 | 카트까지 실제 몸 | 치사 칸까지 몸 | 계획 따라 치사 칸에 걸리는 거리 |")
    print("|---|---|---|---|---|---|---|---|---|")
    for f in sorted(glob.glob(str(cell / "legs" / "*.json*"))):
        r = json.loads(read_text(f))
        t0, t1 = r["t_start"], r["t_end"]
        off = t0 - r["wall_t0"]
        ws = [w + off for w in warn if t0 <= w + off <= t1]
        m = mt.leg_metrics(r, cfg, body, statics)
        plans = mt.within(r["plans"], t0, t1)
        ways = [k for k, _ in groupby(route([q[:2] for q in p[1]]) for p in plans) if k != "-"]
        row = [str(r["repeat"]), r["status"], " → ".join(ways), str(m["blocked"]), str(len(ws))]
        if ws:
            tm = ws[-1]
            fp, cm = nearest(r["footprints"], tm), nearest(r["costmaps"], tm)
            truth = mt.within(r["truth"], t0, t1)
            tp = nearest(truth, fp[0])
            T = compose((tp[1], tp[2], tp[3]), inverse(fit_pose(body, fp[2])))  # 세계 <- odom
            cx = sum(p[0] for p in fp[2]) / len(fp[2])
            cy = sum(p[1] for p in fp[2]) / len(fp[2])
            cells = [[apply(T, p) for p in c] for c in lethal_cells(cm, cx, cy)]
            shape = mv.to_world(body, tp[1], tp[2], tp[3])
            names = r.get("movers_names", [])
            k = min(range(len(r["movers"])), key=lambda i: abs(r["movers"][i][0] - tm))
            cart = mv.mover_shape(cfg["movers"][names[0]], tuple(r["movers"][k][1]))
            kept = nearest(r.get("kept_plans") or r["plans"], tm)[1]
            hit = plan_hits(kept, (tp[1], tp[2]), cells, body)
            row += [f"({tp[1]:.3f}, {tp[2]:.3f}, {math.degrees(tp[3]):.0f}°)",
                    f"{mv.poly_dist(shape, cart) * 100:.1f} cm",
                    f"{min(mv.poly_dist(shape, c) for c in cells) * 100:.1f} cm",
                    "-" if hit is None else f"{hit * 100:.1f} cm 앞"]
        else:
            row += ["-", "-", "-", "-"]
        print("| " + " | ".join(row) + " |")


if __name__ == "__main__":
    main()
