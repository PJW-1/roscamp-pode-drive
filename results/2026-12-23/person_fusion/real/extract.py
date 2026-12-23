#!/usr/bin/env python3
"""실물 기록(로봇 bag + 관제 bag)을 ROS 없이 읽는 npz로 바꾼다. 추적기는 돌리지 않는다.

사용법
    (WSL, ROS Jazzy)  python3 extract.py extract <입력 폴더> <출력 폴더>
        입력 폴더: pc/ pode1/ pode2/ pode3/ 에 각각 *.mcap 또는 *.mcap.zst
    (numpy만)         python extract.py check <출력 폴더>

<pode>.npz (시각은 모두 s, 자세는 x, y, yaw)
    scan_t = 스캔 header stamp, scan_ranges = 돌아오지 않은 빔은 inf, lidar_pose = base_footprint -> 라이다(tf_static)
    odom_base = odom -> base_footprint를 scan_t에서 선형 보간, odom_ok = 앞뒤 tf 표본이 모두 0.15 s 안
    map_odom = stamp가 scan_t 이하인 마지막 map -> odom, map_ok = 그런 값이 있음(없으면 NaN)
    det_t = 검출마다의 header stamp(비었으면 묶음 stamp), det_recv = 관제 bag 수신 시각
    clock_state = 두 bag에 똑같이 든 /<pode>/state의 관제 수신 - 로봇 수신(시계 차이 + 전송 지연)
    clock_camera = 관제 수신 - camera_info stamp, clock_scan = 로봇 수신 - 스캔 stamp, map_tf_age = 로봇 수신 - map -> odom stamp
robots.npz: <pode>_t, <pode>_pose(map -> base_footprint, 5 Hz, 모르면 NaN)
"""
import ctypes
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

PODES = ("pode1", "pode2", "pode3")
ODOM_GAP_S = 0.15
GRID_S = 0.2
EPISODE_GAP_S, STILL_M, MOVE_M = 1.0, 0.15, 0.3


def tsec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def planar(t):
    q = t.rotation
    return (t.translation.x, t.translation.y,
            math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def compose(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[..., 0] - s * b[..., 1], a[..., 1] + s * b[..., 0] + c * b[..., 1],
                     wrap(a[..., 2] + b[..., 2])], axis=-1)


def interpolate(rows, t):
    """(t, x, y, yaw) 행을 t에서 선형 보간. 둘째 값은 앞뒤 표본이 모두 ODOM_GAP_S 안인지."""
    rows = rows[np.unique(rows[:, 0], return_index=True)[1]]
    k = rows[:, 0]
    out = np.stack([np.interp(t, k, rows[:, 1]), np.interp(t, k, rows[:, 2]),
                    wrap(np.interp(t, k, np.unwrap(rows[:, 3])))], axis=-1)
    after = np.searchsorted(k, t, side="left")
    inside = (t >= k[0]) & (t <= k[-1])
    after = np.clip(after, 0, len(k) - 1)
    before = np.where(k[after] == t, after, np.maximum(after - 1, 0))
    return out, inside & (t - k[before] <= ODOM_GAP_S) & (k[after] - t <= ODOM_GAP_S)


def hold(rows, t):
    """stamp가 t 이하인 마지막 행. 없으면 NaN과 False."""
    rows = rows[np.argsort(rows[:, 0], kind="stable")]
    i = np.searchsorted(rows[:, 0], t, side="right") - 1
    return np.where((i >= 0)[:, None], rows[np.maximum(i, 0), 1:], np.nan), i >= 0


def unzstd(src, dst):
    """WSL에 zstd 명령이 없어 libzstd를 바로 부른다."""
    z = ctypes.CDLL("libzstd.so.1")

    class Buf(ctypes.Structure):
        _fields_ = [("p", ctypes.c_void_p), ("size", ctypes.c_size_t), ("pos", ctypes.c_size_t)]

    z.ZSTD_createDStream.restype = ctypes.c_void_p
    z.ZSTD_decompressStream.argtypes = [ctypes.c_void_p, ctypes.POINTER(Buf), ctypes.POINTER(Buf)]
    z.ZSTD_decompressStream.restype = ctypes.c_size_t
    z.ZSTD_freeDStream.argtypes = [ctypes.c_void_p]
    z.ZSTD_isError.argtypes = [ctypes.c_size_t]
    data = Path(src).read_bytes()
    stream = z.ZSTD_createDStream()
    room = ctypes.create_string_buffer(1 << 20)
    inb = Buf(ctypes.cast(ctypes.c_char_p(data), ctypes.c_void_p), len(data), 0)
    left = 1
    with open(dst, "wb") as f:
        while True:
            outb = Buf(ctypes.cast(room, ctypes.c_void_p), len(room), 0)
            left = z.ZSTD_decompressStream(stream, ctypes.byref(outb), ctypes.byref(inb))
            if z.ZSTD_isError(left):
                raise RuntimeError(f"zstd error: {src}")
            f.write(room.raw[:outb.pos])
            if inb.pos == inb.size and outb.pos < outb.size:
                break
    z.ZSTD_freeDStream(stream)
    if left:
        raise RuntimeError(f"truncated zstd: {src}")


def messages(folder, topics, raw_topics=()):
    """폴더 안 mcap을 차례로 읽어 (토픽, 수신 시각, 메시지)를 낸다. raw_topics는 풀지 않은 바이트 그대로."""
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    files = sorted(Path(folder).glob("*.mcap.zst")) or sorted(Path(folder).glob("*.mcap"))
    if not files:
        raise FileNotFoundError(folder)
    for path in files:
        with tempfile.TemporaryDirectory() as tmp:
            if path.suffix == ".zst":
                plain = Path(tmp) / path.stem
                unzstd(path, plain)
            else:
                plain = path
            r = rb.SequentialReader()
            r.open(rb.StorageOptions(uri=str(plain), storage_id="mcap"), rb.ConverterOptions("", ""))
            kinds = {t.name: t.type for t in r.get_all_topics_and_types()}
            r.set_filter(rb.StorageFilter(topics=[t for t in (*topics, *raw_topics) if t in kinds]))
            types = {t: get_message(kinds[t]) for t in topics if t in kinds}
            while r.has_next():
                topic, raw, ns = r.read_next()
                yield topic, ns * 1e-9, raw if topic in raw_topics else deserialize_message(raw, types[topic])
            del r


def static_pose(static, child, parent="base_footprint"):
    out = np.zeros(3)
    while child != parent:
        child, step = static[child]
        out = compose(step, out)
    return out


def read_robot(folder, pode):
    static, odom, amcl, scans, state, age = {}, [], [], [], {}, []
    names = [f"/{pode}/{s}" for s in ("scan", "tf", "tf_static")]
    for topic, recv, m in messages(folder, names, (f"/{pode}/state",)):
        name = topic.rsplit("/", 1)[1]
        if name == "state":
            state.setdefault(m, []).append(recv)
        elif name == "scan":
            scans.append((tsec(m.header.stamp), recv, m))
        else:
            for x in m.transforms:
                pair = (x.header.frame_id, x.child_frame_id)
                if name == "tf_static":
                    static[pair[1]] = (pair[0], planar(x.transform))
                elif pair == ("odom", "base_footprint"):
                    odom.append((tsec(x.header.stamp), *planar(x.transform)))
                elif pair == ("map", "odom"):
                    amcl.append((tsec(x.header.stamp), *planar(x.transform)))
                    age.append(recv - tsec(x.header.stamp))
    scans.sort(key=lambda s: s[0])
    head = scans[0][2]
    fixed = ("angle_min", "angle_increment", "range_min", "range_max")
    for _, _, m in scans:
        if len(m.ranges) != len(head.ranges) or any(getattr(m, k) != getattr(head, k) for k in fixed):
            raise ValueError(f"{pode}: scan geometry changes inside the bag")
    ranges = np.array([m.ranges for _, _, m in scans], dtype=np.float32)
    ranges[~((ranges >= head.range_min) & (ranges <= head.range_max))] = np.inf
    t = np.array([s[0] for s in scans])
    odom, amcl = np.array(odom), np.array(amcl)
    odom_base, odom_ok = interpolate(odom, t)
    map_odom, map_ok = hold(amcl, t)
    out = dict(scan_t=t, scan_ranges=ranges, lidar_pose=static_pose(static, head.header.frame_id),
               odom_base=odom_base, odom_ok=odom_ok, map_odom=map_odom, map_ok=map_ok,
               clock_scan=np.array([s[1] - s[0] for s in scans]), map_tf_age=np.array(age),
               **{("scan_" + k if k.startswith("angle") else k): getattr(head, k) for k in fixed})
    grid = np.arange(t[0], t[-1], GRID_S)
    pose, ok = interpolate(odom, grid)
    pose = compose(hold(amcl, grid)[0], pose)
    pose[~ok] = np.nan
    return out, state, grid, pose


def read_pc(folder):
    dets = {p: [] for p in PODES}
    camera = {p: [] for p in PODES}
    state = {p: {} for p in PODES}
    names = [f"/{p}/{s}" for p in PODES for s in ("vision/detections", "camera/camera_info")]
    for topic, recv, m in messages(folder, names, tuple(f"/{p}/state" for p in PODES)):
        pode, name = topic.strip("/").split("/", 1)
        if name == "state":
            state[pode].setdefault(m, []).append(recv)
        elif name == "camera/camera_info":
            camera[pode].append(recv - tsec(m.header.stamp))
        else:
            for d in m.detections:
                if not d.results:
                    continue
                h, c = d.results[0].hypothesis, d.bbox.center.position
                dets[pode].append((tsec(d.header.stamp) or tsec(m.header.stamp), recv, h.class_id, h.score,
                                   (c.x, c.y), d.header.frame_id or m.header.frame_id))
    return dets, camera, state


def extract(src, out):
    src, out = Path(src), Path(out)
    out.mkdir(parents=True, exist_ok=True)
    dets, camera, pc_state = read_pc(src / "pc")
    robots = {}
    for pode in PODES:
        data, state, robots[pode + "_t"], robots[pode + "_pose"] = read_robot(src / pode, pode)
        # 내용이 같은 state가 한 bag에 두 번 있으면 짝을 정할 수 없어 뺀다
        same = [v[0] - state[k][0] for k, v in pc_state[pode].items() if len(v) == 1 and len(state.get(k, ())) == 1]
        d = dets[pode]
        np.savez_compressed(
            out / f"{pode}.npz", **data, clock_state=np.array(same), clock_camera=np.array(camera[pode]),
            det_t=np.array([x[0] for x in d]), det_recv=np.array([x[1] for x in d]),
            det_kind=np.array([x[2] for x in d], dtype=str), det_score=np.array([x[3] for x in d]),
            det_xy=np.array([x[4] for x in d], dtype=float).reshape(-1, 2),
            det_frame=np.array([x[5] for x in d], dtype=str))
    np.savez_compressed(out / "robots.npz", **robots)


def spread(v):
    if not len(v):
        return "none"
    p = np.percentile(v, [0, 5, 50, 95, 100]) * 1e3
    return "n={} min={:.1f} p5={:.1f} median={:.1f} p95={:.1f} max={:.1f} ms".format(len(v), *p)


def episodes(z):
    """person 검출을 지도 좌표로 옮겨 1 s 넘는 틈에서 자른다. 한 덩이에 여러 자리가 섞일 수 있어 max_same도 적는다."""
    who = np.flatnonzero(z["det_kind"] == "person")
    who = who[np.argsort(z["det_t"][who], kind="stable")]
    t, st = z["det_t"][who], z["scan_t"]
    i = np.clip(np.searchsorted(st, t), 1, len(st) - 1)
    i -= t - st[i - 1] < st[i] - t
    use = z["odom_ok"][i] & z["map_ok"][i] & (np.abs(st[i] - t) <= ODOM_GAP_S)
    pose = compose(z["map_odom"][i], z["odom_base"][i])
    xy = compose(pose, np.c_[z["det_xy"][who], np.zeros(len(who))])[:, :2][use]
    print(f"  person not placed in map: {np.sum(~use)} of {len(who)}; "
          f"stamp equals a scan stamp: {np.mean(np.abs(st[i] - t) < 1e-6) if len(who) else 0:.3f}")
    t = t[use]
    print("  class start_s dur_s n max_same net_m extent_m x y   (start from first scan)")
    for k in np.split(np.arange(len(t)), np.flatnonzero(np.diff(t) > EPISODE_GAP_S) + 1):
        if not len(k):
            continue
        p = xy[k]
        mid = np.median(p, axis=0)
        extent = max(np.hypot(*(p - q).T).max() for q in p)
        still = np.hypot(*(p - mid).T).max() <= STILL_M
        kind = "still" if still else "move" if extent > MOVE_M else "between"
        print("  {:7s} {:8.2f} {:6.2f} {:4d} {:2d} {:6.3f} {:6.3f} {:6.2f} {:6.2f}".format(
            kind, t[k[0]] - st[0], t[k[-1]] - t[k[0]], len(k), np.unique(t[k], return_counts=True)[1].max(),
            np.hypot(*(p[-1] - p[0])), extent, *mid))


def check(out):
    for pode in PODES:
        z = np.load(Path(out) / f"{pode}.npz")
        z = {k: z[k] for k in z.files}
        print(f"== {pode}")
        print("  " + " ".join(f"{k}{v.shape}" for k, v in z.items() if v.ndim))
        print("  " + " ".join(f"{k}={float(v):.6g}" for k, v in z.items() if not v.ndim), "lidar_pose", z["lidar_pose"])
        t = z["scan_t"]
        print(f"  scan_t {t[0]:.3f} .. {t[-1]:.3f} span {t[-1] - t[0]:.1f} s, median rate {1 / np.median(np.diff(t)):.2f} Hz, "
              f"longest gap {np.diff(t).max():.2f} s, median returns {np.median(np.isfinite(z['scan_ranges']).sum(1)):.0f}")
        print(f"  odom_ok {z['odom_ok'].mean():.4f} map_ok {z['map_ok'].mean():.4f}")
        print("  detections", dict(zip(*[a.tolist() for a in np.unique(z["det_kind"], return_counts=True)])),
              "frames", np.unique(z["det_frame"]).tolist())
        dated = z["det_t"] > 0  # 스캔을 받기 전의 끊김 표시는 stamp가 0
        if dated.any():
            print(f"  det_t {z['det_t'][dated].min():.3f} .. {z['det_t'][dated].max():.3f}, zero stamps {np.sum(~dated)} "
                  f"{np.unique(z['det_kind'][~dated]).tolist()}")
        for k in ("clock_state", "clock_camera", "clock_scan", "map_tf_age"):
            print(f"  {k}: {spread(z[k])}")
        print(f"  det_recv - det_t: {spread((z['det_recv'] - z['det_t'])[dated])}")
        episodes(z)
    r = np.load(Path(out) / "robots.npz")
    for pode in PODES:
        t, p = r[pode + "_t"], r[pode + "_pose"]
        print(f"robots {pode}: t{t.shape} pose{p.shape} known {np.isfinite(p).all(1).mean():.4f} "
              f"x {np.nanmin(p[:, 0]):.2f}..{np.nanmax(p[:, 0]):.2f} y {np.nanmin(p[:, 1]):.2f}..{np.nanmax(p[:, 1]):.2f}")


if __name__ == "__main__":
    {"extract": extract, "check": check}[sys.argv[1]](*sys.argv[2:])
