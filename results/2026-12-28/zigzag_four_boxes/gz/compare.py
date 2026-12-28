#!/usr/bin/env python3
"""실물 bag 한 구간과 시뮬 판들을 같은 셈법으로 비교하고, 궤적을 상자 위에 겹쳐 그린다.
compare.py <시뮬 결과 폴더> <장면 이름> <실물 bag> <t0> <t1>   → 표는 화면에, 그림은 <결과 폴더>/tracks.png"""
import json
import math
import sys
from pathlib import Path

import matplotlib
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3] / "tools/nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

plt.rcParams["font.family"] = "Noto Sans CJK JP"  # 한글이 들어 있다


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(bag, ns):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[f"/{ns}/{k}" for k in ("scan", "odom", "tf")]))
    odom, m2o, scans = [], [], []
    while r.has_next():
        n, d, t = r.read_next()
        t, m = t * 1e-9, deserialize_message(d, get_message(types[n]))
        if n.endswith("odom"):
            p, v = m.pose.pose, m.twist.twist
            odom.append((t, p.position.x, p.position.y, yaw(p.orientation), v.linear.x, v.angular.z))
        elif n.endswith("tf"):
            m2o += [(t, x.transform.translation.x, x.transform.translation.y, yaw(x.transform.rotation))
                    for x in m.transforms if x.header.frame_id.strip("/").endswith("map")]
        else:
            scans.append((t, np.array(m.ranges), m.angle_min, m.angle_increment))
    return np.array(odom), np.array(m2o), scans


def body_dist(x, y):
    """점마다 몸 발자국 다각형까지의 거리. 몸 안이면 음수(파고든 깊이)"""
    p = np.c_[x, y]
    a = np.array(BODY)
    b = np.roll(a, -1, axis=0)
    e = b - a
    w = p[:, None] - a
    k = np.clip((w * e).sum(2) / (e * e).sum(1), 0, 1)
    d = np.linalg.norm(w - k[..., None] * e, axis=2).min(1)
    side = e[:, 0] * w[..., 1] - e[:, 1] * w[..., 0]
    return np.where((side < 0).all(1) | (side > 0).all(1), -d, d)


def run(odom, m2o, scans, t0, t1):
    """달린 시간 · 멈춤 · 제자리 회전 · 라이다 최소 거리와 그때의 x, 지도 틀 궤적(AMCL)"""
    move = odom[((abs(odom[:, 4]) > .01) | (abs(odom[:, 5]) > .05)) & (odom[:, 0] >= t0 - 1) & (odom[:, 0] <= t1 + .5)]
    a, b = move[0, 0], move[-1, 0]
    o = odom[(odom[:, 0] >= a) & (odom[:, 0] <= b)]
    dt, still, turn = np.diff(o[:, 0]), abs(o[:-1, 4]) < .01, abs(o[:-1, 5]) >= .05
    k = np.maximum(np.searchsorted(m2o[:, 0], o[:, 0]) - 1, 0)
    c, s = np.cos(m2o[k, 3]), np.sin(m2o[k, 3])
    track = np.c_[m2o[k, 1] + c * o[:, 1] - s * o[:, 2], m2o[k, 2] + s * o[:, 1] + c * o[:, 2]]
    near, raw = (math.inf, 0.0), (math.inf, 0.0, 0.0)
    for t, r, lo, inc in scans:
        if a - 1 <= t <= b + .5:
            at = track[min(np.searchsorted(o[:, 0], t), len(o) - 1), 0]
            ang = math.pi + lo + np.arange(len(r)) * inc
            ok = np.isfinite(r) & (r > .10) & (r < 1.5)  # 10 cm 안쪽은 로봇 몸
            x, y = r[ok] * np.cos(ang[ok]) - .017, r[ok] * np.sin(ang[ok])
            d = np.hypot(np.maximum(np.maximum(x - .040, -.076 - x), 0), np.maximum(abs(y) - .056, 0))
            near = min(near, (d.min(), at))
            ok = np.isfinite(r) & (r > .05) & (r < 1.5)  # 5 cm는 라이다가 재는 가장 가까운 거리
            raw = min(raw, (body_dist(r[ok] * np.cos(ang[ok]) - .017, r[ok] * np.sin(ang[ok])).min(), at, t - a))
    return dict(time=b - a, stop=dt[still & ~turn].sum(), turn=dt[still & turn].sum(), near=near[0], raw=raw,
                length=np.hypot(*np.diff(o[:, 1:3], axis=0).T).sum(), track=track)


out, scene, bag, t0, t1 = Path(sys.argv[1]), sys.argv[2], sys.argv[3], float(sys.argv[4]), float(sys.argv[5])
cfg, body, statics = mv.load(HERE / "scene.yaml"), mt.footprint(), mt.arena_rects()
BODY = body


def near_raw(q):
    return 100 * q["raw"][0], 100 * q["raw"][1], q["raw"][2]


line = "| {} | {} | {} | {:.1f} | {:.1f} | {:.1f} | {:.1f} | {:.1f} (x {:.0f}, {:.1f} s) | {} | {:.2f} |".format
print("| | 도착 | 접촉 | 달린 시간 s | 멈춤 s | 제자리 회전 s | 라이다 최소 거리 cm (10 cm 안쪽 점 버림) | 라이다 최소 거리 cm (버리지 않음) | 몸과 물체의 참 거리 cm | 달린 거리 m |\n|---|---|---|---|---|---|---|---|---|---|")
real = run(*read(bag, "pode2"), t0, t1)
print(line("실물", "-", "-", real["time"], real["stop"], real["turn"], 100 * real["near"], *near_raw(real), "-", real["length"]))
sim, tracks = read(out / "bag", "pode1"), []
for f in sorted(out.glob("legs/*.json")):
    rec = json.loads(f.read_text(encoding="utf-8"))
    m, q = mt.leg_metrics(rec, cfg, body, statics), run(*sim, rec["t_start"], rec["t_end"])
    tracks.append(np.array(mt.within(rec["truth"], rec["t_start"], rec["t_end"]))[:, 1:3])
    print(line(f"시뮬 {m['repeat'] + 1}", f"{m['status']}, 목표에서 {100 * m['end_err_m']:.1f} cm", m["collisions"], q["time"], q["stop"], q["turn"],
               100 * q["near"], *near_raw(q), f"{100 * m['body_min_m']:.1f}", q["length"]))

fig, ax = plt.subplots(figsize=(13, 7.5))
for r in statics[4:]:
    ax.fill(*(100 * np.array(r)).T, color="#d5d8dc", lw=0)
for n in cfg["scenarios"][scene]:
    m = cfg["movers"][n]
    ax.fill(*(100 * np.array(mv.mover_shape(m, mv.pose_at(m, 0.0)))).T, fc="#e8c39e", ec="#8a5a2b", lw=1.2)
    side, name = (8, "남쪽 통로를 막은 물체") if n == "box_5" else (0, f"상자 {n[4]}")
    ax.text(100 * m.path[0][0] + side, 100 * m.path[0][1], name, ha="left" if side else "center", va="center", fontsize=11)
for i, t in enumerate(tracks):
    ax.plot(*(100 * t).T, color="#2a78d6", lw=1.3, alpha=.8, label=f"시뮬 {len(tracks)}판 (참 위치)" if i == 0 else None)
ax.plot(*(100 * real["track"]).T, color="#d6452a", lw=2.6, label="실물 1회 (AMCL 추정 위치)")
for p, name in ((cfg["start"], "출발"), (cfg["goal"], "도착")):
    ax.plot(100 * p["x"], 100 * p["y"], "k+", ms=12, mew=2)
    ax.annotate(name, (100 * p["x"], 100 * p["y"]), xytext=(0, 12 if name == "출발" else -22), textcoords="offset points", ha="center", fontsize=11)
ax.set(xlim=(10, 185), ylim=(0, 98), aspect="equal", xlabel="x (cm, 동쪽)", ylabel="y (cm, 북쪽)",
       title=f"{'RL 정책' if scene.startswith('rl') else 'MPPI (A3g)'}: 상자 네 개 사이를 지난 두 바퀴 가운데의 자취")
ax.legend(loc="upper center", bbox_to_anchor=(.5, -.13), ncol=2, frameon=False, fontsize=11)
ax.spines[["top", "right"]].set_visible(False)
fig.savefig(out / "tracks.png", dpi=130, bbox_inches="tight")
