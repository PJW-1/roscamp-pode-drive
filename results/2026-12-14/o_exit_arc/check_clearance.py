"""out_out 고정 길의 몸 띠(±0.085)와 벽 · 북쪽 벽(O 도크) · OUT_DOCK · O로 들어오는 길 · 서는 점 사이 여유를 잰다.
쓰기: PYTHONPATH=pc/fleet_core python3 check_clearance.py [지도 yaml]"""
import sys
from itertools import pairwise

from fleet_core.fleet_map.geometry import point_segment_distance
from fleet_core.fleet_map.fleet_map import load_fleet_map as load_site

BAND = 0.085
site = load_site(sys.argv[1]) if len(sys.argv) > 1 else load_site('v7')
out = site.edge('O', 'O_OUT').points
print('out_out 점:', [tuple(round(v, 3) for v in p[:2]) for p in out])
print(f"서쪽 벽 x=0까지 띠 여유: {min(p[0] for p in out) - BAND:.3f} m")
print(f"북쪽 벽 y=0.98까지 띠 여유: {0.98 - max(p[1] for p in out) - BAND:.3f} m")
x0, y0, x1, y1 = site.zones['OUT_DOCK'].rects[0]
print(f"OUT_DOCK 남쪽 끝 y {y0}: O_OUT 중심까지 {y0 - site.node_pose('O_OUT')[1]:.3f} m")


def seg_gap(a_pts, b_pts):
    best = 9.0
    for p in a_pts:
        for q, r in pairwise(b_pts):
            best = min(best, point_segment_distance(p, q, r))
    for p in b_pts:
        for q, r in pairwise(a_pts):
            best = min(best, point_segment_distance(p, q, r))
    return best


def dense(pts, step=0.01):
    outp = []
    for a, b in pairwise(pts):
        n = max(1, int(((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** 0.5 / step))
        outp += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return outp + [pts[-1][:2]]


# O에서 떨어진 곳(y < 0.80)만 본다. O 근처는 모든 길이 O에서 만난다
low = [p for p in dense(out) if p[1] < 0.80]
for a, b in (('O_IN', 'O'), ('O_X', 'O'), ('O_IN', 'O_F'), ('O_X', 'O_F'), ('O_F', 'O_OUT')):
    e = site.edge(a, b)
    if e is None:
        continue
    other = [p for p in dense(e.points) if p[1] < 0.80]
    if a == 'O_F' and b == 'O_OUT':
        continue
    if other:
        print(f"out_out(y<0.80)과 {a}->{b}(y<0.80) 중심선 간격 {seg_gap(low, other):.3f} m (몸 띠 둘 {2 * BAND:.3f})")
oo = site.node_pose('O_OUT')
for n in ('O_IN', 'E-1', 'E-2', 'E-3', 'O_X'):
    p = site.node_pose(n)
    print(f"O_OUT-{n} 거리 {((oo[0] - p[0]) ** 2 + (oo[1] - p[1]) ** 2) ** 0.5:.3f} m")
