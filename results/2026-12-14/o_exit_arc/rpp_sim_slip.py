"""rpp_sim.py에 응답 지연(tau), 회전 미끄럼(slip), 늦은 위치 보정(period마다 gain만큼)을 넣어
지금 길에서 실제 틈(5.1 5.3 2.2 6.5 / -4.7 cm)을 다시 만드는지 본다. 단순화된 모델이다(README 한계 참고).
쓰기: python3 rpp_sim_slip.py <pode_fsm 소스 폴더>
"""
import importlib.util
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('sim', os.path.join(HERE, 'rpp_sim.py'))
sim = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sim)
from pode_fsm.geometry import Polyline, joined_rest, poses_along  # noqa: E402


def run(route_pts, start, tau, slip, period, gain):
    x, y, th = start
    ex = ey = eth = 0.0
    rest, _, _ = joined_rest(Polyline(route_pts), 0.0, 0.10, (x, y), 0.02, 3.0)
    path = [(px, py) for px, py, _ in poses_along(rest, -math.pi / 2, 0.05)]
    v = w = vc = wc = 0.0
    worst, t, i0, last_u = 9.0, 0.0, 0, 0.0
    while t < 20:
        hx, hy, hth = x + ex, y + ey, th + eth
        d = [math.hypot(px - hx, py - hy) for px, py in path[i0:i0 + 40]]
        i0 += d.index(min(d))
        if y < 0.65:
            break
        look = min(max(abs(v) * sim.L_T, sim.L_MIN), sim.L_MAX)
        car = path[-1]
        for j in range(i0, len(path)):
            if math.hypot(path[j][0] - hx, path[j][1] - hy) >= look:
                a = path[j - 1] if j > i0 else (hx, hy)
                b = path[j]
                dx, dy = b[0] - a[0], b[1] - a[1]
                fx, fy = a[0] - hx, a[1] - hy
                A, B, C = dx * dx + dy * dy, 2 * (fx * dx + fy * dy), fx * fx + fy * fy - look * look
                u = (-B + math.sqrt(max(B * B - 4 * A * C, 0))) / (2 * A) if A > 0 else 1
                u = min(max(u, 0), 1)
                car = (a[0] + dx * u, a[1] + dy * u)
                break
        cx = math.cos(-hth) * (car[0] - hx) - math.sin(-hth) * (car[1] - hy)
        cy = math.sin(-hth) * (car[0] - hx) + math.cos(-hth) * (car[1] - hy)
        ang = math.atan2(cy, cx)
        if abs(ang) > sim.ROT_MIN:
            vc = 0
            wc = max(min(math.copysign(sim.ROT_W, ang), wc + sim.ROT_ACC * sim.DT), wc - sim.ROT_ACC * sim.DT)
        else:
            k = 2 * cy / max(cx * cx + cy * cy, 1e-3)
            vc = sim.V
            if abs(k) > 1e-6 and 1 / abs(k) < sim.R_MIN:
                vc *= (1 / abs(k)) / sim.R_MIN
            vc = max(vc, sim.V_MIN)
            wc = vc * k
        f = sim.DT / max(tau, sim.DT)
        v += (vc - v) * f
        w += (wc - w) * f
        wt = (1 - slip) * w
        x += v * math.cos(th) * sim.DT
        y += v * math.sin(th) * sim.DT
        th += wt * sim.DT
        eth += (w - wt) * sim.DT
        ex += v * (math.cos(th + eth) - math.cos(th)) * sim.DT
        ey += v * (math.sin(th + eth) - math.sin(th)) * sim.DT
        t += sim.DT
        if t - last_u >= period:
            last_u = t
            ex *= 1 - gain
            ey *= 1 - gain
            eth *= 1 - gain
        worst = min(worst, sim.body_min_x(x, y, th))
    return worst


if __name__ == '__main__':
    cur = [sim.O, (0.18, 0.854), (0.18, 0.64)]
    print('tau slip period gain | 지금 길 5번 몸~서쪽 벽 틈 cm (실제 5.1 5.3 2.2 6.5 / -4.7)')
    for tau in (0.1, 0.2, 0.3):
        for slip in (0.0, 0.1, 0.2, 0.3):
            for period, gain in ((0.3, 0.5), (0.5, 0.5)):
                g = [run(cur, (sx, sy, math.radians(sh)), tau, slip, period, gain) * 100
                     for *_, sx, sy, sh in sim.STARTS]
                print(f'{tau:.1f} {slip:.1f} {period:.1f} {gain:.1f} | ' + ' '.join(f'{v:5.1f}' for v in g))
