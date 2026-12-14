"""O 출발 다리(out_out)를 RPP 운동학으로 흉내 내 몸~서쪽 벽 틈을 비교한다(헤드리스 길 모양 확인).

로봇이 받는 길은 pode_fsm의 joined_rest · poses_along(모서리 반지름 0.10, 5 cm 간격)을 그대로 쓴다.
RPP는 pode3가 실제로 쓴 FollowPath 값(속도 비례 앞보기 0.8 s · 0.10~0.25, 곡률 감속 0.25, 최저 0.05,
제자리 회전 0.70 rad · 1.0 rad/s · 가속 3.2)만 넣었다. 위치 추정 오차와 바퀴 미끄럼은 없다.
쓰기: python3 rpp_sim.py <pode_fsm 소스 폴더>
"""
import math
import sys

sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else '../../../../pode/pode_fsm')
from pode_fsm.geometry import Polyline, joined_rest, poses_along  # noqa: E402

FOOT = [(0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049),
        (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042), (-0.049, -0.049),
        (-0.029, -0.056), (0.029, -0.056), (0.036, -0.031), (0.040, -0.021)]
STARTS = [('1214_s3', 'pode1', 0.3195, 0.8965, -179.5), ('1214_s3', 'pode1', 0.3338, 0.8957, 176.8),
          ('1214_s3', 'pode3', 0.3330, 0.8823, -178.9), ('1214_s3', 'pode3', 0.3260, 0.8925, -176.9),
          ('1214_s3r', 'pode3', 0.3484, 0.9333, -173.3)]
O, O_OUT = (0.285, 0.887), (0.18, 0.64)
V, L_T, L_MIN, L_MAX, R_MIN, V_MIN = 0.12, 0.8, 0.10, 0.25, 0.25, 0.05
ROT_MIN, ROT_W, ROT_ACC, DT = 0.70, 1.0, 3.2, 0.05


def body_min_x(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return min(x + c * px - s * py for px, py in FOOT)


def body_max_y(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return max(y + s * px + c * py for px, py in FOOT)


def run(route_pts, start):
    x, y, th = start
    route = Polyline(route_pts)
    rest, _, _ = joined_rest(route, 0.0, 0.10, (x, y), 0.02, 3.0)
    poses = poses_along(rest, -math.pi / 2, 0.05)
    path = [(px, py) for px, py, _ in poses]
    v = w = 0.0
    worst, north, track, t = 9.0, 9.0, [], 0.0
    stall = 0.0
    i0 = 0
    while t < 20.0:
        # 가장 가까운 점 앞으로 자르기
        d = [math.hypot(px - x, py - y) for px, py in path[i0:i0 + 40]]
        i0 += d.index(min(d))
        if math.hypot(path[-1][0] - x, path[-1][1] - y) < 0.03 or y < O_OUT[1] + 0.01:
            break
        look = min(max(abs(v) * L_T, L_MIN), L_MAX)
        car = path[-1]
        for j in range(i0, len(path)):
            if math.hypot(path[j][0] - x, path[j][1] - y) >= look:
                a = path[j - 1] if j > i0 else (x, y)
                b = path[j]
                # 원과 선분의 교점(뒤쪽 점이 원 안)
                dx, dy = b[0] - a[0], b[1] - a[1]
                fx, fy = a[0] - x, a[1] - y
                A, B, C = dx * dx + dy * dy, 2 * (fx * dx + fy * dy), fx * fx + fy * fy - look * look
                disc = max(B * B - 4 * A * C, 0.0)
                u = (-B + math.sqrt(disc)) / (2 * A) if A > 0 else 1.0
                car = (a[0] + dx * min(max(u, 0.0), 1.0), a[1] + dy * min(max(u, 0.0), 1.0))
                break
        cx = math.cos(-th) * (car[0] - x) - math.sin(-th) * (car[1] - y)
        cy = math.sin(-th) * (car[0] - x) + math.cos(-th) * (car[1] - y)
        ang = math.atan2(cy, cx)
        if abs(ang) > ROT_MIN:
            v = 0.0
            w = max(min(math.copysign(ROT_W, ang), w + ROT_ACC * DT), w - ROT_ACC * DT)
        else:
            k = 2 * cy / max(cx * cx + cy * cy, 1e-3)
            v = V
            if abs(k) > 1e-6 and 1 / abs(k) < R_MIN:
                v *= (1 / abs(k)) / R_MIN
            v = max(v, V_MIN)
            w = v * k
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        th += w * DT
        t += DT
        if v < 0.01:
            stall += DT
        worst = min(worst, body_min_x(x, y, th))
        north = min(north, 0.98 - body_max_y(x, y, th))
        track.append((x, y))
    cmin = min(p[0] for p in track)
    return worst, cmin, north, t, stall


def arc_route(r, steps=6):
    """O에서 서쪽 보기로 시작해 반지름 r로 남쪽까지 도는 원호, 그 끝에서 O_OUT(0.18, 0.64)으로 곧게(기울어짐)."""
    cx, cy = O[0], O[1] - r
    pts = [O] + [(cx - r * math.sin(a), cy + r * math.cos(a))
                 for a in (math.pi / 2 * i / steps for i in range(1, steps + 1))]
    return pts + [O_OUT]


SHAPES = {'지금 [O, (0.18, 0.854), O_OUT]': [O, (0.18, 0.854), O_OUT]}
for r in (0.07, 0.08, 0.09, 0.10, 0.105):
    SHAPES[f'원호 r {r:.3f} (끝 x {O[0] - r:.3f} -> O_OUT 0.18)'] = arc_route(r)

# 사용자 결정(12-14 오후): Q1 · Q2처럼 꺾는 점과 O_OUT을 함께 동쪽으로 2 cm
SHIFT = {'지금: 꺾는 점 (0.18, 0.854), O_OUT (0.18, 0.64)': [O, (0.18, 0.854), (0.18, 0.64)],
         '꺾는 점만 +2 cm, O_OUT 그대로': [O, (0.20, 0.854), (0.18, 0.64)],
         '꺾는 점 · O_OUT 둘 다 +2 cm(채택)': [O, (0.20, 0.854), (0.20, 0.64)]}

if __name__ == '__main__':
    print('길 모양 | 몸~서쪽 벽 최소 틈(5번: 3단계 4 + 이번) | 중심 최소 x | 몸~북쪽 벽 최소 | 다리 시간 · 제자리 회전 시간(최대)')
    for name, pts in SHAPES.items():
        res = [run(pts, (sx, sy, math.radians(sh))) for _, _, sx, sy, sh in STARTS]
        print(f"{name:36s} | {' '.join(f'{g * 100:5.1f}' for g, *_ in res)} cm | "
              f"{min(c for _, c, *_ in res):.3f} | {min(n for _, _, n, *_ in res) * 100:4.1f} cm | "
              f"{max(t for *_, t, _ in res):4.1f} s · {max(s for *_, s in res):3.1f} s")
    print()
    print('2 cm 옮기기 | 몸~서쪽 벽 최소 틈(5번) | 중심 최소 x | 다리 시간')
    for name, pts in SHIFT.items():
        O_OUT = pts[-1]
        res = [run(pts, (sx, sy, math.radians(sh))) for _, _, sx, sy, sh in STARTS]
        print(f"{name:40s} | {' '.join(f'{g * 100:5.1f}' for g, *_ in res)} cm | "
              f"{min(c for _, c, *_ in res):.3f} | {max(t for *_, t, _ in res):4.1f} s")
