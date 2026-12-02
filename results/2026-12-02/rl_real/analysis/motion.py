"""RL 실물 판의 움직임 나누기. 12-02 mppi_pi4_real/analysis/motion.py와 같은 기준이다.
  zstd -d ../robot/pode2/*/*.mcap.zst  (처음 한 번)
  source /opt/ros/jazzy/setup.bash && python3 motion.py 1202_rl_a [판 ...] > motion.txt
움직임은 odom 속도로 0.5 s 칸마다 가른다. 칸의 평균 v, |w|로:
  forward v > 0.03 m/s / rotate v <= 0.03이고 |w| > 0.15 rad/s / stop |v| < 0.01이고 |w| < 0.05 / 그 밖 slow.
범위는 첫 cmd_vel 움직임부터 마지막까지다. cmd_vel 움직임이 30 s 넘게 빈 틈(사람을 기다린 시간)은 뺀다.
"""
from __future__ import annotations

import collections
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
BAGS = HERE.parent / "robot" / "pode2"
CELL = 0.5
GAP = 30.0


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
    for tag in sys.argv[1:]:
        bag = read(BAGS / tag, {"/pode2/cmd_vel", "/pode2/odom"})
        cmd = [(t, m.linear.x, m.angular.z) for t, m in bag["/pode2/cmd_vel"]]
        moving = [t for t, v, w in cmd if abs(v) > 0.005 or abs(w) > 0.05]
        t0, t1 = moving[0], moving[-1]
        gaps = [(a, b) for a, b in zip(moving, moving[1:]) if b - a > GAP]
        cut = sum(b - a for a, b in gaps)
        cells: dict[int, list] = collections.defaultdict(list)
        for t, m in bag["/pode2/odom"]:
            if t0 <= t <= t1 and not any(a < t < b for a, b in gaps):
                tw = m.twist.twist
                cells[int((t - t0) / CELL)].append((tw.linear.x, tw.angular.z))
        count: collections.Counter = collections.Counter()
        for k in range(int((t1 - t0) / CELL) + 1):
            mid = t0 + (k + 0.5) * CELL
            if any(a < mid < b for a, b in gaps):
                continue
            vals = cells.get(k)
            if not vals:
                count["nodata"] += 1
                continue
            v = sum(a for a, _ in vals) / len(vals)
            w = sum(abs(b) for _, b in vals) / len(vals)
            count[classify(v, w)] += 1
        secs = {k: n * CELL for k, n in sorted(count.items())}
        fwd = [v for t, v, _ in cmd if t0 <= t <= t1 and v > 0.03]
        back = sum(1 for t, v, _ in cmd if t0 <= t <= t1 and v < -0.005)
        wmax = max(abs(w) for t, _, w in cmd if t0 <= t <= t1)
        print(f"{tag}: span {t1 - t0 - cut:.1f} s (기다린 틈 {cut:.1f} s 뺌), odom cells (s) {secs}, "
              f"cmd forward mean {sum(fwd) / len(fwd):.3f} m/s, cmd 후진 표본 {back}, |w| 최대 {wmax:.2f} rad/s")


if __name__ == "__main__":
    main()
