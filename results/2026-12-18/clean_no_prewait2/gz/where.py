#!/usr/bin/env python3
"""접촉이 난 때 · 자리와 앞뒤의 관제 사건 · Nav2 로그를 찍는다(판정에 쓰지 않음). where.py <판 폴더> [앞뒤 초=8]"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import judge  # noqa: E402

oj, folder, span = judge.oj, Path(sys.argv[1]), float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
truth, _ = oj.read_bag(folder)
body, events = oj.mt.footprint(), judge.read_events(folder)
things = {"walls": oj.mt.arena_rects(), **{n: [r] for n, r in oj.boxes(folder).items()}}
t0 = min(p[0][0] for p in truth.values())


def gap(p, rect):
    return oj.mv.poly_dist(oj.mv.to_world(body, *p[1:]), rect)


for k, a in enumerate(oj.ROBOTS):
    for b in oj.ROBOTS[k + 1:]:
        other = {q[0]: q for q in oj.dense(truth[b], 0.05)}
        both = [(p, other[p[0]]) for p in oj.dense(truth[a], 0.05) if p[0] in other and math.dist(p[1:3], other[p[0]][1:3]) <= 0.3]
        if not both:
            continue
        low, p, q = min((gap(p, oj.mv.to_world(body, *q[1:])), p, q) for p, q in both)
        if low > 0.02:
            continue
        t = p[0] * 0.05
        print(f"== {a} - {b}: 최소 {low * 100:.2f} cm, t {t - t0:.1f} s, {a} ({p[1]:.3f}, {p[2]:.3f}, {math.degrees(p[3]):.0f}°), {b} ({q[1]:.3f}, {q[2]:.3f}, {math.degrees(q[3]):.0f}°)")
        for p, q in [x for x in both if abs(x[0][0] * 0.05 - t) <= 3][::12]:
            print(f"   {p[0] * 0.05 - t0:7.1f} {a} ({p[1]:.3f}, {p[2]:.3f}, {math.degrees(p[3]):6.1f}°) {b} ({q[1]:.3f}, {q[2]:.3f}, {math.degrees(q[3]):6.1f}°) 틈 {gap(p, oj.mv.to_world(body, *q[1:])) * 100:.1f} cm")

for r in oj.ROBOTS:
    for name, rects in things.items():
        near = [(min(gap(p, q) for q in rects), p) for p in truth[r]]
        low, p = min(near)
        if low > 0.002:
            continue
        rect = min(rects, key=lambda q: gap(p, q))
        hit = [q[0] for d, q in near if d <= 0.0]
        print(f"== {r} - {name}: 최소 {low * 100:.2f} cm, t {p[0] - t0:.1f} s, 자세 ({p[1]:.3f}, {p[2]:.3f}, {math.degrees(p[3]):.0f}°), 닿은 표본 {len(hit)}개"
              f"{f' {hit[0] - t0:.1f} ~ {hit[-1] - t0:.1f} s' if hit else ''}, 상대 {[tuple(round(v, 3) for v in c) for c in rect]}")
        track = [q for q in truth[r] if abs(q[0] - p[0]) <= span]
        for q in track[::max(1, len(track) // 16)]:
            print(f"   {q[0] - t0:7.1f} ({q[1]:.3f}, {q[2]:.3f}, {math.degrees(q[3]):6.1f}°) 틈 {min(gap(q, c) for c in rects) * 100:.1f} cm")
        for t, who, code, text in events:
            if abs(t - p[0]) <= span and (who == r or r in text):
                print(f"   사건 {t - t0:7.1f} {who} {code} {text[:150]}")
        for m in oj.LOG.finditer(oj.log_text(folder)):
            if m[2] == r and abs(float(m[1]) - p[0]) <= span:
                print(f"   로그 {float(m[1]) - t0:7.1f} {m[3]} {m[4][:150]}")
