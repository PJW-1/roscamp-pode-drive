"""로봇 bag에서 위치 추정 채점에 쓰는 값만 배열로 읽는다. 한 번 읽은 것은 npz로 남겨 다시 쓴다."""
from __future__ import annotations

import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    """a ∘ b. 마지막 축이 (x, y, yaw)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[..., 0] - s * b[..., 1],
                     a[..., 1] + s * b[..., 0] + c * b[..., 1],
                     wrap(a[..., 2] + b[..., 2])], -1)


def inverse(a):
    a = np.asarray(a, float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([-c * a[..., 0] - s * a[..., 1], s * a[..., 0] - c * a[..., 1],
                     -a[..., 2]], -1)


def _stamp(m) -> float:
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def _read(bag: Path, ns: str) -> dict:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [f"/{ns}/{n}" for n in ("odom", "tf", "scan", "imu_raw")]
    try:  # 도킹 구간 표시용. fleet_interfaces가 없는 환경이면 건너뛴다
        get_message("fleet_interfaces/msg/RobotState")
        want.append(f"/{ns}/state")
    except ModuleNotFoundError:
        pass
    r.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in types]))
    odom, m2o, scan_t, ranges, imu, st_t, st_v = [], [], [], [], [], [], []
    head = (0.0, 0.0)
    while r.has_next():
        name, data, t = r.read_next()
        kind = name.rsplit("/", 1)[-1]
        m = deserialize_message(data, get_message(types[name]))
        if kind == "odom":
            p, v = m.pose.pose, m.twist.twist
            odom.append((_stamp(m), p.position.x, p.position.y, yaw_of(p.orientation),
                         v.linear.x, v.angular.z, t / 1e9))
        elif kind == "tf":
            for g in m.transforms:
                if g.header.frame_id == "map" and g.child_frame_id == "odom":
                    q = g.transform
                    # 받은 시각, 자세, 스캔 시각(도장에서 transform_tolerance 1 s를 뺀 값)
                    m2o.append((t / 1e9, q.translation.x, q.translation.y, yaw_of(q.rotation),
                                _stamp(g) - 1.0))
        elif kind == "scan":
            scan_t.append((_stamp(m), m.scan_time, t / 1e9))
            ranges.append(np.asarray(m.ranges, np.float32))
            head = (m.angle_min, m.angle_increment)
        elif kind == "imu_raw":
            w, a = m.angular_velocity, m.linear_acceleration
            imu.append((_stamp(m), w.x, w.y, w.z, a.x, a.y, a.z, yaw_of(m.orientation), t / 1e9))
        else:
            st_t.append(t / 1e9)
            st_v.append(m.state)
    n = max(len(x) for x in ranges)
    return dict(odom=np.array(odom), m2o=np.array(m2o).reshape(-1, 5), scan_t=np.array(scan_t),
                ranges=np.array([x for x in ranges if len(x) == n]),
                keep=np.array([len(x) == n for x in ranges]), head=np.array(head),
                imu=np.array(imu).reshape(-1, 9), st_t=np.array(st_t), st_v=np.array(st_v, dtype=str))


def load(bag, ns: str) -> SimpleNamespace:
    """bag: mcap 파일 또는 폴더. 폴더에 파일이 여럿이면 이어서 읽는다."""
    bag = Path(bag)
    folder = bag if bag.is_dir() else bag.parent
    cache = folder / f"loc_{ns}_{bag.stem if bag.is_file() else 'all'}.npz"
    if not cache.exists():
        files = [bag] if bag.is_file() else sorted(bag.glob("*.mcap"))
        parts = [_read(f, ns) for f in files]
        tmp = cache.with_name(f"{cache.stem}.{os.getpid()}.npz")  # 여럿이 동시에 읽어도 깨지지 않게
        np.savez_compressed(tmp, **{k: parts[0][k] if k == "head" else
                                      np.concatenate([p[k] for p in parts]) for k in parts[0]})
        tmp.replace(cache)
    d = SimpleNamespace(**np.load(cache))
    d.scan_t = d.scan_t[d.keep]
    for k in ("odom", "imu"):  # 시각 도장 순서대로, 같은 시각은 하나만
        a = getattr(d, k)
        if len(a):
            setattr(d, k, a[np.unique(a[:, 0], return_index=True)[1]])
    return d


def interp_pose(t, tt, pose):
    """pose(N×3)를 시각 t에서 선형 보간한다. 방향은 풀어서 잇는다."""
    th = np.unwrap(pose[:, 2])
    return np.stack([np.interp(t, tt, pose[:, 0]), np.interp(t, tt, pose[:, 1]),
                     np.interp(t, tt, th)], -1)
