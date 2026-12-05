"""출고 도크 O를 나서는 길(out_out)의 몸 여유: 예전 꺾은 길과 새 원호 길을 같은 방법으로 잰다(읽기만 한다).

쓰기: python clearance.py            (표를 낸다)
      python clearance.py --points R (반지름 R 원호 길의 지도용 꺾는 점을 낸다)

몸: nav2_params.yaml local footprint(14각형). 벽: 지도 bounds(북쪽 0.98, 서쪽 0.0, 단차 면).
두 가지로 잰다.
1) 길 위 이상 주행: pode_fsm이 실제로 보내는 길(모서리를 turn_radius 0.10으로 둥글린 길)의 점마다
   몸이 길 방향을 본다고 두고 몸 꼭짓점이 벽에 가장 가까운 값.
2) RPP 흉내: 앞보기 0.10 m, |carrot 각| > 0.70 rad이면 제자리 회전(nav2_params FollowPath 값)으로
   몸을 옮기며 잰다. 출발 자세는 O에서 옆(북쪽 +)과 앞(동쪽 +, O보다 덜 온 거리)을 바꾼다.
"""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "pode" / "pode_fsm")]
from pode_fsm.geometry import rounded  # noqa: E402

FP = [(0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049), (-0.071, 0.042),
      (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042), (-0.049, -0.049), (-0.029, -0.056),
      (0.029, -0.056), (0.036, -0.031), (0.040, -0.021)]
NORTH, WEST = 0.98, 0.0
O, O_OUT, OLD_BEND = (0.285, 0.882), (0.18, 0.62), (0.18, 0.854)
TURN_R, LOOK, ROT_MIN = 0.10, 0.10, 0.70
OLD = [O, OLD_BEND, O_OUT]


def gaps(x, y, th):
    c, s = math.cos(th), math.sin(th)
    pts = [(x + fx * c - fy * s, y + fx * s + fy * c) for fx, fy in FP]
    return NORTH - max(p[1] for p in pts), min(p[0] for p in pts) - WEST


def arc_path(r, step_deg=5.0):
    """O에서 서쪽을 보고 바로 왼쪽(남쪽)으로 도는 반지름 r 원호, 그 접선으로 O_OUT까지."""
    cx, cy = O[0], O[1] - r
    dx, dy = O_OUT[0] - cx, O_OUT[1] - cy
    d = math.hypot(dx, dy)
    if d <= r:
        raise ValueError(f"O_OUT is inside the circle of radius {r}")
    beta = math.atan2(dy, dx) % math.tau - math.acos(r / d)  # 처음 닿는 접점(반시계로 돈다)
    n = max(1, math.ceil(math.degrees(beta - math.pi / 2) / step_deg))
    pts = [(cx + r * math.cos(math.pi / 2 + (beta - math.pi / 2) * k / n),
            cy + r * math.sin(math.pi / 2 + (beta - math.pi / 2) * k / n)) for k in range(n + 1)]
    return pts + [O_OUT]


def pivots(points, start_yaw=math.pi, step_deg=1.0):
    """지도에 적힌 길 그대로: 곧은 구간에서는 길 방향을 보고, 꺾는 점에서는 제자리에서 돈다."""
    worst, yaw = [math.inf, math.inf], start_yaw
    for a, b in zip(points, points[1:]):
        want = math.atan2(b[1] - a[1], b[0] - a[0])
        turn = math.remainder(want - yaw, math.tau)
        n = max(1, math.ceil(abs(math.degrees(turn)) / step_deg))
        for k in range(n + 1):
            g = gaps(*a, yaw + turn * k / n)
            worst = [min(worst[0], g[0]), min(worst[1], g[1])]
        yaw = want
    return tuple(worst)


def ideal(points):
    pts = rounded(points, TURN_R)
    worst = (math.inf, math.inf)
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        th = math.atan2(by - ay, bx - ax)
        for f in (0.0, 1.0):
            n, w = gaps(ax + f * (bx - ax), ay + f * (by - ay), th)
            worst = (min(worst[0], n), min(worst[1], w))
    return worst


def dense(points, step=0.002):
    out = [points[0]]
    for a, b in zip(points, points[1:]):
        k = max(1, math.ceil(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / k, a[1] + (b[1] - a[1]) * i / k) for i in range(1, k + 1)]
    return out


def rpp(points, back=0.0, side=0.0, yaw_err=0.0, look=LOOK):
    """RPP 기하만 흉내낸다. 북쪽, 서쪽 최소 여유와 제자리에서 돈 각을 낸다."""
    path = dense(rounded(points, TURN_R))
    x, y, th = O[0] + back, O[1] + side, math.pi + yaw_err
    i, worst, spun, steps = 0, list(gaps(x, y, th)), 0.0, 0
    while math.dist((x, y), path[-1]) > 0.05 and steps < 20000:
        steps += 1
        i = min(range(i, min(len(path), i + 200)), key=lambda k: math.dist((x, y), path[k]))
        carrot = next((p for p in path[i:] if math.dist((x, y), p) >= look), path[-1])
        lx = math.cos(-th) * (carrot[0] - x) - math.sin(-th) * (carrot[1] - y)
        ly = math.sin(-th) * (carrot[0] - x) + math.cos(-th) * (carrot[1] - y)
        ang = math.atan2(ly, lx)
        if abs(ang) > ROT_MIN:
            d = math.copysign(math.radians(0.5), ang)
            th += d
            spun += abs(d)
        else:
            k = 2.0 * ly / (lx * lx + ly * ly)
            ds = 0.001
            th += k * ds
            x, y = x + math.cos(th) * ds, y + math.sin(th) * ds
        n, w = gaps(x, y, th)
        worst = [min(worst[0], n), min(worst[1], w)]
    return worst[0], worst[1], math.degrees(spun)


ARC = 0.14  # 지도 갈래 o_exit_arc의 반지름


def table():
    print("A. 기준 자세, 북쪽 벽까지 cm")
    print(f"  O에 서쪽 보고 섬                {100 * gaps(*O, math.pi)[0]:5.2f}")
    spin = min(gaps(*O, math.pi + math.radians(a / 10))[0] for a in range(0, 901))
    print(f"  O에서 제자리 90도 회전          {100 * spin:5.2f}")
    print()
    print("B. 길 위 이상 주행, cm: 북쪽 벽 / 서쪽 벽")
    print("  (1) 지도 점 그대로, 꺾는 점에서 제자리 회전  (2) pode_fsm이 turn_radius 0.10으로 둥글린 길을 따라감")
    rows = [("예전 out_out", OLD)] + [(f"원호 r={r:.3f}", arc_path(r)) for r in (0.105, 0.12, 0.13, 0.14, 0.15)]
    for name, pts in rows:
        p1, p2 = pivots(pts), ideal(pts)
        length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        end = math.degrees(math.atan2(pts[-1][1] - pts[-2][1], pts[-1][0] - pts[-2][0]) % math.tau - math.pi)
        print(f"  {name:13s} (1) {100 * p1[0]:5.2f} / {100 * p1[1]:5.2f}   (2) {100 * p2[0]:5.2f} / {100 * p2[1]:5.2f}"
              f"   길이 {length:.3f} m, 끝 직선 {math.dist(pts[-2], pts[-1]):.3f} m, 돈 각 {end:.1f}도")
    print()
    print("C. RPP 흉내, 북쪽 벽까지 최소 cm / 제자리에서 돈 각(도). 열: O에 선 옆 오차(북쪽 +)")
    sides = (-0.02, -0.01, 0.0, 0.01, 0.02)
    for look in (0.10, 0.15, 0.20, 0.25):
        for back in (0.0, 0.05):
            print(f" 앞보기 {look:.2f} m, O보다 {100 * back:.0f} cm 덜 옴: "
                  + "  ".join(f"{100 * s:+4.1f}cm   " for s in sides))
            for name, pts in (("예전", OLD), (f"원호 {ARC}", arc_path(ARC))):
                cells = [rpp(pts, back, s, look=look) for s in sides]
                print(f"    {name:10s} " + "  ".join(f"{100 * n:5.2f}/{a:3.0f}" for n, _, a in cells)
                      + f"   서쪽 최소 {100 * min(c[1] for c in cells):.1f}")
    print()
    print("D. RPP 흉내(앞보기 0.10 m, O에 섬), O에서 방향 오차별. 음수는 북쪽으로 돌아 있음")
    for yaw in (-20, -15, -7, 0, 7, 12):
        cells = [rpp(pts, 0.0, 0.0, math.radians(yaw)) for pts in (OLD, arc_path(ARC))]
        print(f"  {yaw:+3d}도: 예전 {100 * cells[0][0]:5.2f}/{cells[0][2]:3.0f}   "
              f"원호 {100 * cells[1][0]:5.2f}/{cells[1][2]:3.0f}")


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--points":
        print([[round(x, 4), round(y, 4)] for x, y in arc_path(float(sys.argv[2]))[1:-1]])
    else:
        table()
