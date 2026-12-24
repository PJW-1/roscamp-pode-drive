"""한 로봇이 벽 · 진열대에 가까웠던 구간을 0.2 s마다 적는다: touch_track.py <판 폴더> <로봇> <시작 s> <끝 s> (시뮬 초)
판정에는 쓰지 않는다. 판의 녹화(bag)가 있어야 한다. WSL에서 그 판의 빌드를 source한 뒤 돌린다."""
import math
import sys
from bisect import bisect_right
from pathlib import Path

import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools/nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

folder, rob, t0, t1 = Path(sys.argv[1]), sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
rects, body = mt.arena_rects(), mt.footprint()
names = ["남벽", "북벽", "서벽", "동벽"] + [f"진열대{i + 1}" for i in range(len(rects) - 4)]
rd = rb.SequentialCompressionReader()
rd.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in rd.get_all_topics_and_types()}
want = {f"/{rob}/{k}" for k in ("amcl_pose", "cmd_vel", "state", "plan", "sim/truth")}
rd.set_filter(rb.StorageFilter(topics=sorted(want & set(types))))
got, wall, stamp = {k: [] for k in want}, None, None


def pose(p):
    return p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w)


while rd.has_next():
    topic, raw, ns = rd.read_next()
    if topic.endswith("sim/truth"):
        msg = deserialize_message(raw, types[topic])
        wall, stamp = ns * 1e-9, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        got[topic].append((stamp, *pose(msg.pose.pose)))
        continue
    if wall is None or not t0 - 12 <= (now := stamp + ns * 1e-9 - wall) <= t1 + 2:
        continue
    msg = deserialize_message(raw, types[topic])
    if topic.endswith("amcl_pose"):
        got[topic].append((now, *pose(msg.pose.pose)))
    elif topic.endswith("cmd_vel"):
        cmd = getattr(msg, "twist", msg)
        got[topic].append((now, cmd.linear.x, cmd.angular.z))
    elif topic.endswith("state"):
        got[topic].append((now, msg.state, msg.local_yield))
    else:
        got[topic].append((now, [(q.pose.position.x, q.pose.position.y) for q in msg.poses]))


def at(kind, t):
    rows = got[f"/{rob}/{kind}"]
    k = bisect_right(rows, t, key=lambda r: r[0]) - 1
    return rows[k] if k >= 0 else None


def nearest(p):
    return min((mv.poly_dist(mv.to_world(body, *p[1:]), r), n) for n, r in zip(names, rects, strict=True))


def to_rect(q, r):
    xs, ys = [k[0] for k in r], [k[1] for k in r]
    return math.hypot(max(min(xs) - q[0], 0, q[0] - max(xs)), max(min(ys) - q[1], 0, q[1] - max(ys)))


truth = [p for p in got[f"/{rob}/sim/truth"] if t0 <= p[0] <= t1]
low = min((*nearest(p), p[0]) for p in truth)
print(f"lowest {100 * low[0]:.2f} cm {low[1]} at {low[2]:.2f} s")
print("때 s (x, y, 방향 도) | 틈 cm, 물체 | 중심에서 그 물체까지 cm | 마지막 길에서 그 물체까지 cm | AMCL 오차 cm, 도 | 명령 m/s, rad/s | 상태")
due = t0
for p in truth:
    if p[0] < due and p[0] != low[2]:
        continue
    due = max(due, p[0] + 0.2)
    gap, name = nearest(p)
    rect = rects[names.index(name)]
    amcl, cmd, state, plan = (at(k, p[0]) for k in ("amcl_pose", "cmd_vel", "state", "plan"))
    real = at("sim/truth", amcl[0]) if amcl else None
    err = f"{100 * math.dist(amcl[1:3], real[1:3]):.1f}, {math.degrees(math.remainder(amcl[3] - real[3], math.tau)):+.1f}" if real else "-"
    way = f"{100 * min(to_rect(q, rect) for q in plan[1]):.1f}" if plan and plan[1] else "-"
    print(f"{p[0]:.2f} ({p[1]:.3f}, {p[2]:.3f}, {math.degrees(p[3]):+.0f}) | {100 * gap:.2f}, {name} | {100 * to_rect(p[1:3], rect):.1f} | {way} | {err} |"
          f" {f'{cmd[1]:+.2f}, {cmd[2]:+.2f}' if cmd else '-'} | {' '.join(state[1:]).strip() if state else '-'}")
