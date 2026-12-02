"""12-02 pode2 실측 세 판의 움직임 나누기와 MPPI 호출 조각을 낸다.
  zstd -d ../robot/pode2/*/*.mcap.zst  (처음 한 번)
  source /opt/ros/jazzy/setup.bash && python3 motion.py > motion.txt
움직임은 odom 속도(바퀴가 실제로 낸 값)로 0.5 s 칸마다 가른다. 칸의 평균 v, |w|로:
  forward v > 0.03 m/s / rotate v <= 0.03이고 |w| > 0.15 rad/s / stop |v| < 0.01이고 |w| < 0.05 / 그 밖 slow.
범위는 첫 cmd_vel 움직임(|v| > 0.005 또는 |w| > 0.05)부터 마지막까지다. odom이 없는 칸은 nodata.
MPPI 호출 조각: compute_ms 사이가 0.5 s 넘게 비면 새 조각. 조각 끝(마지막 조각 제외)이
가장 최근 /plan 뒤 0.08 s 안이면 "새 경로 직후"로 센다.
"""
from __future__ import annotations

import bisect
import collections
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
BAGS = HERE.parent / "robot" / "pode2"
RUNS = [("1202_l1", True), ("1202_rpp", False), ("1202_l1_once", True)]
CELL = 0.5


def read(path: Path, want: set[str]) -> dict[str, list]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    out: dict[str, list] = {k: [] for k in want}
    while r.has_next():
        topic, data, stamp = r.read_next()
        if topic in want:
            out[topic].append((stamp * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return out


def classify(v: float, w: float) -> str:
    if v > 0.03:
        return "forward"
    if abs(w) > 0.15:
        return "rotate"
    if abs(v) < 0.01 and abs(w) < 0.05:
        return "stop"
    return "slow"


def main() -> None:
    for tag, mppi in RUNS:
        bag = read(BAGS / tag, {"/pode2/cmd_vel", "/pode2/odom", "/pode2/plan"})
        cmd = [(t, m.linear.x, m.angular.z) for t, m in bag["/pode2/cmd_vel"]]
        moving = [t for t, v, w in cmd if abs(v) > 0.005 or abs(w) > 0.05]
        t0, t1 = moving[0], moving[-1]
        cells: dict[int, list] = collections.defaultdict(list)
        for t, m in bag["/pode2/odom"]:
            if t0 <= t <= t1:
                tw = m.twist.twist
                cells[int((t - t0) / CELL)].append((tw.linear.x, tw.angular.z))
        count: collections.Counter = collections.Counter()
        for k in range(int((t1 - t0) / CELL) + 1):
            vals = cells.get(k)
            if not vals:
                count["nodata"] += 1
                continue
            v = sum(a for a, _ in vals) / len(vals)
            w = sum(abs(b) for _, b in vals) / len(vals)
            count[classify(v, w)] += 1
        secs = {k: n * CELL for k, n in sorted(count.items())}
        fwd = [v for t, v, _ in cmd if t0 <= t <= t1 and v > 0.03]
        print(f"{tag}: span {t1 - t0:.1f} s, odom cells (s) {secs}, "
              f"cmd forward mean {sum(fwd) / len(fwd):.3f} m/s")
        if not mppi:
            continue
        comp = read(BAGS / f"{tag}_mppi", {"/pode2/FollowPathMPPI/compute_ms"})
        ct = [t for t, _ in comp["/pode2/FollowPathMPPI/compute_ms"]]
        ends = [a for a, b in zip(ct, ct[1:]) if b - a > 0.5]
        plans = sorted(t for t, _ in bag["/pode2/plan"])
        near = 0
        for e in ends:
            i = bisect.bisect_right(plans, e) - 1
            if i >= 0 and e - plans[i] <= 0.08:
                near += 1
        print(f"  MPPI pieces {len(ends) + 1}, piece ends within 0.08 s after a /plan: "
              f"{near}/{len(ends)}")


if __name__ == "__main__":
    main()
