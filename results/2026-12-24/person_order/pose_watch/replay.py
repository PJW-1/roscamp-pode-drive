"""위치 잃음 확인(pode_fsm loc_watch)을 녹화에 돌려 본다. WSL에서 ROS를 source하고 부른다.

replay.py sim <판 폴더의 bag/bag_0.mcap> <로봇>   시뮬 녹화(/<로봇>/scan · state · sim/truth가 있어야 한다)
replay.py real <loc_score 자료 폴더> <녹화 이름>  실물 녹화(tools/real_pode/loc_score가 만든 bags/<이름>/loc_*_all.npz와 truth/<이름>.npz)
1초에 한 번 스캔을 로봇이 말한 자리에서 맞대고, 잃음 · 되찾음이 나온 때와 그때의 참 오차를 적는다.
"""
import glob
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "pode" / "pode_fsm"))
from pode_fsm.loc_trust import WallMap, laser_pose  # noqa: E402
from pode_fsm.loc_watch import LocWatch, WallGrid, WatchParams, compare  # noqa: E402

MOUNT = (-0.017, 0.0, math.pi)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def track(rows):
    a = np.array(rows, float)
    a[:, 3] = np.unwrap(a[:, 3])
    return lambda t: tuple(np.interp(t, a[:, 0], a[:, k]) for k in (1, 2, 3)) if a[0, 0] <= t <= a[-1, 0] else None


def sim(bag, robot):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[f"/{robot}/{k}" for k in ("scan", "state", "sim/truth")]))
    scans, said, true = [], [], []
    while r.has_next():
        name, raw, ns = r.read_next()
        t = ns * 1e-9
        if name.endswith("scan") and scans and t - scans[-1][0] < 0.95:
            continue
        m = deserialize_message(raw, get_message(types[name]))
        if name.endswith("scan"):
            scans.append((t, np.array(m.ranges, np.float32), m.angle_min, m.angle_increment))
        elif name.endswith("state"):
            if m.state != "LOCALIZING":
                said.append((t, m.pose.x, m.pose.y, m.pose.theta))
        else:
            p = getattr(m, "pose", m)
            p = getattr(p, "pose", p)
            true.append((t, p.position.x, p.position.y, yaw(p.orientation)))
    return scans, track(said), track(true), ROOT / "sim/fleet_gz_sim/maps/arena_v7_fine.yaml"


def real(folder, name):
    d = np.load(glob.glob(f"{folder}/bags/{name}/loc_*_all.npz")[0])
    truth = np.load(f"{folder}/truth/{name}.npz")["truth"]
    odom, m2o, at = d["odom"], d["m2o"], d["scan_t"][d["keep"]][:, 0]
    base = track(odom[:, :4])
    a0, da = d["head"]
    scans, last = [], -9.0
    for k, t in enumerate(at):
        if t - last >= 1.0 and m2o[0, 4] <= t:
            last = t
            scans.append((t, d["ranges"][k], a0, da))

    def said(t):
        o = base(t)
        x, y, w = m2o[max(np.searchsorted(m2o[:, 4], t) - 1, 0), 1:4]
        return o and (x + math.cos(w) * o[0] - math.sin(w) * o[1], y + math.sin(w) * o[0] + math.cos(w) * o[1], w + o[2])

    good = truth[truth[:, 6] > 0]

    def true(t):
        j = np.searchsorted(good[:, 0], t)
        return tuple(good[j, 1:4]) if j < len(good) and abs(good[j, 0] - t) < 0.2 else None
    return scans, said, true, ROOT / "tools/real_pode/maps/arena_v7_fine.yaml"


def main(kind, *what):
    scans, said, true, map_file = {"sim": sim, "real": real}[kind](*what)
    grid, watch, looks, worst = WallGrid(WallMap.from_yaml(map_file)), LocWatch(WatchParams()), 0, 0.0
    for t, ranges, a0, da in scans:
        here, g = said(t), true(t)
        if here is None or g is None:
            continue
        off, looks = math.dist(here[:2], g[:2]) * 100, looks + 1
        worst = max(worst, off)
        if watch.step(t, compare(grid, laser_pose(here, MOUNT), ranges, a0, da, 0.05, 12.0, watch.p), here):
            turn = abs(math.degrees(math.remainder(here[2] - g[2], math.tau)))
            print(f"  {t - scans[0][0]:.0f} s {watch.note} | true error {off:.1f} cm {turn:.0f} deg")
    print(*what, f"looks {looks}, worst error {worst:.1f} cm")


if __name__ == "__main__":
    main(*sys.argv[1:])
