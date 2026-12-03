"""청소 기준 2·4 원인 판별(보고서 11.8.1의 방법). 저장소의 결과 파일과 관제 계획 코드만 쓴다(bag 없음).
python3 cause_check.py  (작업 폴더의 pc/fleet_core를 path에 넣는다)"""
import json
import math
import re
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "pc/fleet_core"), str(ROOT / "pc/fleet_core/test")]
from fleet_core import coverage as cov  # noqa: E402
from fleet_core.fleet_map.geometry import point_segment_distance  # noqa: E402
from fleet_core.common.params import load_params  # noqa: E402
from test_zone_cleaning import World  # noqa: E402

R01 = ROOT / "results/2026-12-01"
STOP_M = 0.05  # Nav2 goal checker xy 허용치(nav2_params general_goal_checker)
ROT_MIN, W_MAX, ACC = 0.70, 1.0, 3.2  # FollowWall.rpp / FollowPath 제자리 회전 값
TAPER = 0.20

w = World(None, params=replace(load_params(), clean_edge_every=1))
plan = w.t._clean_plan


def dense(pts, step=0.002):
    r = cov.rounded(pts, plan.radius)
    out = []
    for a, b in zip(r, r[1:]):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return out + [r[-1]]


def wrap(a):
    return math.remainder(a, math.tau)


def spin_time(turn):
    """제자리 회전 turn(rad)에 드는 시간: 0에서 W_MAX까지 ACC로 오른 뒤 W_MAX."""
    if turn <= 0:
        return 0.0
    ramp = W_MAX / ACC
    a_ramp = 0.5 * ACC * ramp * ramp
    return math.sqrt(2 * turn / ACC) if turn <= a_ramp else ramp + (turn - a_ramp) / W_MAX


print("# H4-a: 계획 경로 위 이상적인 멈춤 자리(끝 0.05 m 원에 처음 드는 점, 자세 오차 0)")
for k, pts in enumerate(plan.edges):
    path = dense(pts)
    end = path[-1]
    stop = next(p for p in path if math.dist(p, end) <= STOP_M)
    wall = min(stop[0] - plan.grid.box[0], plan.grid.box[2] - stop[0],
               stop[1] - plan.grid.box[1], plan.grid.box[3] - stop[1])
    on = plan.on_edge(stop)
    line = ""
    if on:
        i = min(range(len(pts) - 1), key=lambda j: point_segment_distance(stop, pts[j], pts[j + 1]))
        finish = [stop, *pts[i + 1:]]
        line = f", 마치는 다리 {len(finish)}점 edge_clear {plan.edge_clear(finish)}"
    print(f"edge {k}: 끝 {tuple(round(v, 4) for v in end)}, 멈춤 {tuple(round(v, 4) for v in stop)}, "
          f"벽 {wall * 1000:.1f} mm, on_edge {on}{line}")

print()
print("# H4-b: edge 3 시작 제자리 돌기 = 그 자리 yaw와 edge 3 첫 구간 방향의 차 - 0.70 rad")
pat = re.compile(r"== (\S+) edge 3 leg .*\n\s+t\+\s*([\d.]+)\.\.\s*([\d.]+) \(([\d.]+)s\) w ([+-][\d.]+) at "
                 r"\(([-\d.]+),([-\d.]+),\s*([-\d.]+)\)")
for name in ("spin_check_1201b.txt", "spin_check_1201c.txt"):
    text = (R01 / "cleaner_fix_gz3" / name).read_text()
    for run, t0, t1, dur, w0, x, y, yawd in pat.findall(text):
        if float(t0) > 0.5:
            continue  # 다리 처음 돌기만
        here = (float(x), float(y))
        sent, _ = plan.way(here, plan.edges[3][0])
        first = math.atan2(sent[1][1] - sent[0][1], sent[1][0] - sent[0][0])
        diff = abs(wrap(first - math.radians(float(yawd))))
        pred = spin_time(diff - ROT_MIN)
        print(f"{name[11:16]} {run}: yaw {float(yawd):6.1f}, 첫 구간 {math.degrees(first):6.1f}, 차 "
              f"{math.degrees(diff):5.1f}°, 돌 각 {math.degrees(diff - ROT_MIN):5.1f}°, 예측 {pred:.2f} s, "
              f"잰 {float(dur):.2f} s (차 {abs(pred - float(dur)):.2f} s), 첫 w {w0}")

print()
print("# H2: edge 2 동쪽 벽 dip의 2 cm 밑 표본(세 묶음)")
files = [("12-01", R01 / "cleaner_fix_gz2/cause_1201.jsonl"), ("11.5", R01 / "cleaner_fix_gz2/cause_1201b.jsonl"),
         ("11.7", R01 / "cleaner_fix_gz3/cause_1201c.jsonl")]
e2 = dense(plan.edges[2])
left = [0.0] * len(e2)
for i in range(len(e2) - 2, -1, -1):
    left[i] = left[i + 1] + math.dist(e2[i], e2[i + 1])
for tag, f in files:
    for line in f.read_text().splitlines():
        d = json.loads(line)
        rows = d["c2"]["rows"]
        row = rows.get("edge 2|clean_edge_2|dip|E", {})
        outs = [o for o in d["c2"]["out_samples"]
                if o["leg"] == "edge 2" and o["wall"] == "E" and o["gap_mm"] < 20]
        if not outs:
            print(f"{tag} {d['run']}: 동쪽 dip {row.get('n', 0)}표본 중 2 cm 밑 0")
            continue
        fw = [o["fw"] for o in outs if o.get("fw")]
        msg = (f"{tag} {d['run']}: 동쪽 dip {row['n']}표본 중 2 cm 밑 {len(outs)}, 틈 "
               f"{min(o['gap_mm'] for o in outs):.1f}~{max(o['gap_mm'] for o in outs):.1f} mm, y "
               f"{min(o['y'] for o in outs):.3f}~{max(o['y'] for o in outs):.3f}, yaw "
               f"{min(o['yaw_deg'] for o in outs):.0f}~{max(o['yaw_deg'] for o in outs):.0f}°, 참 몸 중심 경로 벽 쪽 "
               f"{min(o['path_dev_mm'] for o in outs):.1f}~{max(o['path_dev_mm'] for o in outs):.1f} mm, AMCL x − 참 "
               f"{min(o['amcl_minus_truth_mm'][0] for o in outs):.1f}~"
               f"{max(o['amcl_minus_truth_mm'][0] for o in outs):.1f} mm")
        if fw:
            shifts = [x["shift"] for x in fw]
            seen0 = sum(1 for x in fw if x["seen"] and x["shift"] == 0)
            e = [(x["meas"] - x["exp"]) * 1000 for x in fw]
            front = max(abs(o["fw"]["meas"] * 1000 - o["centre_wall_mm"]) for o in outs if o.get("fw"))
            amcl_dev = [86 - x["exp"] * 1000 for x in fw if x["shift"] == 0]
            ws = [left[min(range(len(e2)), key=lambda i: math.dist(e2[i], (o["x"], o["y"])))] / TAPER
                  for o in outs]
            msg += (f"\n    FollowWall: seen {sum(x['seen'] for x in fw)}/{len(fw)}, shift "
                    f"{min(shifts) * 1000:.1f}~{max(shifts) * 1000:.1f} mm (상한 20), seen인데 shift 0 {seen0}, "
                    f"e = meas − exp {min(e):+.0f}~{max(e):+.0f} mm(양수 = 벽 쪽으로 옮김), |meas − 참 중심–벽| 최대 "
                    f"{front:.1f} mm, shift 0 표본의 AMCL 틀 경로 벽 쪽 {min(amcl_dev):.0f}~{max(amcl_dev):.0f} mm, "
                    f"taper 무게 {min(ws):.2f}~{min(1.0, max(ws)):.2f}")
        print(msg)
