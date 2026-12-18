#!/usr/bin/env python3
"""두 로봇이 가까워진 때의 시간표: pair.py <판 폴더> <로봇 a> <로봇 b> <시작 s> <끝 s> [간격 s]
시각은 시뮬 시간. 몸 사이 거리(겹치면 깊이를 빼기 값으로), 참 속도(몸 앞 방향), 낸 명령, 그때의 길이 상대 몸을 지나는지를 적는다."""
import math
import sys
from bisect import bisect_right
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import items as it  # noqa: E402
import judge as jd  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

folder, pair = Path(sys.argv[1]), sys.argv[2:4]
t0, t1 = float(sys.argv[4]), float(sys.argv[5])
step = float(sys.argv[6]) if len(sys.argv) > 6 else 0.25


def read():
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    # 압축 안 된 bag(녹화기가 끝맺지 못해 reindex로 메타데이터만 다시 만든 판)은 압축 읽개가 받지 않는다
    reader = rb.SequentialCompressionReader() if "compression_mode: FILE" in (folder / "bag/metadata.yaml").read_text() else rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    truth, cmd, plan, clock = ({r: [] for r in pair} for _ in range(4))
    want = {f"/{r}/{topic}": (kind, r) for r in pair for topic, kind in (
        ("sim/truth", "truth"), ("cmd_vel", "cmd"), ("plan" if r == jd.CLEANER else "plan_kept", "plan"))}
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        if topic not in want:
            continue
        kind, r = want[topic]
        m = deserialize_message(raw, types[topic])
        if kind == "truth":
            p, q, s = m.pose.pose.position, m.pose.pose.orientation, m.header.stamp
            t = s.sec + s.nanosec * 1e-9
            truth[r].append((t, p.x, p.y, 2.0 * math.atan2(q.z, q.w)))
            clock[r].append((ns, t))
        elif kind == "cmd":
            cmd[r].append((ns, m.linear.x, m.angular.z))  # 머리글이 없어 받은 시각을 시뮬 시간으로 옮긴다
        else:
            s = m.header.stamp
            plan[r].append((s.sec + s.nanosec * 1e-9, [(p.pose.position.x, p.pose.position.y) for p in m.poses]))
    for r in pair:
        keys = [c[0] for c in clock[r]]
        cmd[r] = [(clock[r][max(0, bisect_right(keys, ns) - 1)][1], v, w) for ns, v, w in cmd[r]]
        truth[r].sort()
    return truth, cmd, plan


def depth(a, b):
    """겹친 깊이: a를 두 중심을 잇는 쪽으로 밀어 떨어질 때까지의 거리(m)."""
    d = math.dist(a[:2], b[:2])
    ux, uy = (a[0] - b[0]) / d, (a[1] - b[1]) / d
    return next(k * 1e-4 for k in range(2000) if mv.poly_dist(mv.to_world(body, a[0] + ux * k * 1e-4, a[1] + uy * k * 1e-4, a[2]), mv.to_world(body, *b)) > 0)


def last(rows, t):
    i = bisect_right([r[0] for r in rows], t) - 1
    return rows[i] if i >= 0 else None


truth, cmd, plan = read()
body = mt.footprint()
print("t | 몸 사이 cm | " + " | ".join(f"{r}: 자리 · 방향(도) · 참 속도 · 명령 v, w · 길 나이 s · 남은 길 0.4 m와 상대 몸 cm" for r in pair))
n = 0
while (t := t0 + n * step) <= t1:
    n += 1
    here = {r: it.at(truth[r], t) for r in pair}
    if None in here.values():
        continue
    poly = {r: mv.to_world(body, *here[r]) for r in pair}
    cells = []
    for r, o in (pair, pair[::-1]):
        x, y, yaw = here[r]
        a, b = it.at(truth[r], t - 0.1), it.at(truth[r], t + 0.1)
        v = ((b[0] - a[0]) * math.cos(yaw) + (b[1] - a[1]) * math.sin(yaw)) / 0.2 if a and b else math.nan
        c, p = last(cmd[r], t), last(plan[r], t)
        near = "-"
        if p and p[1]:
            i = min(range(len(p[1])), key=lambda k: math.dist(p[1][k], (x, y)))
            far, ahead = 0.0, [p[1][i]]
            for a0, b0 in zip(p[1][i:], p[1][i + 1:], strict=False):  # 점 사이도 2 mm마다 본다
                m = max(1, math.ceil(math.dist(a0, b0) / 0.002))
                ahead += [(a0[0] + (b0[0] - a0[0]) * k / m, a0[1] + (b0[1] - a0[1]) * k / m) for k in range(1, m + 1)]
                far += math.dist(a0, b0)
                if far > 0.4:
                    break
            # 길의 점(로봇 중심이 갈 자리)과 상대 몸의 거리. 몸 반폭 5.6 cm보다 작으면 길대로 가면 닿는다
            near = f"{100 * min(mv.poly_dist([q, (q[0] + 1e-4, q[1]), (q[0], q[1] + 1e-4)], poly[o]) for q in ahead):.1f}"
        cells.append(f"({x:.2f}, {y:.2f}) {math.degrees(yaw):4.0f} {v:+.2f} [{c[1]:+.2f}, {c[2]:+.1f}] {t - p[0]:.1f} {near}" if c and p else f"({x:.2f}, {y:.2f})")
    gap = mv.poly_dist(poly[pair[0]], poly[pair[1]])
    gap = gap if gap > 0 else -depth(here[pair[0]], here[pair[1]])  # 빼기 값은 겹친 깊이
    print(f"{t:.2f} | {100 * gap:5.1f} | " + " | ".join(cells))
