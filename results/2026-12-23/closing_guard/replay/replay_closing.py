#!/usr/bin/env python3
"""다가오면 멈춤 기록 재생(README 2.2절): 12-23 실물 로봇 bag에 판정을 기본값 그대로 다시 돌려 괜히 멈추는 횟수를 센다.

사용법(WSL, ROS Jazzy와 fleet_interfaces가 든 환경: RobotState를 읽는다)
    source /opt/ros/jazzy/setup.bash; source <fleet_interfaces가 든 install>/local_setup.bash
    python3 replay_closing.py <bag 폴더> <지도 yaml> <출력 폴더>
      bag 폴더: <pode>_<run>/ 와 pc_<run>/ (data/real-1217-3robot 가지에서 꺼내 metadata의
                compression_format을 zstd, compression_mode를 FILE, 파일 이름을 .mcap.zst로 고친 것)
    출력: <출력 폴더>/<run>_<pode>.txt · .json, all.json

판정과 세기(README 2.2절)
- 스캔마다 360 레이(observation.cpp scan_to_rays, obs_max 2.0 m)를 만들고, 라이다 원점의 odom 자세(odom -> base_footprint
  TF를 스캔 stamp에서 선형 보간, base -> rplidar_link는 tf_static)와 base yaw로 ClosingGuard.add_scan(stamp, now=bag 수신
  시각)을 부른다. 스캔은 수신 차례로 넣고, controller가 돌지 않던 때도 늘 넣는다(늘 켜 둔 것과 같다).
- 걸림을 0.3 s 유지로 이어 한 덩이로 묶는다(덩이 = 첫 걸림부터 마지막 걸림 + 0.3 s).
- 전진 명령 구간: 전진 > 0.01 m/s인 cmd_vel을 받은 때부터 다음 cmd_vel까지(길어야 0.5 s).
- 멈춤: 덩이의 걸림 가운데 하나라도 전진 명령 구간 안. 멈춘 시간 = 덩이와 전진 구간의 겹침. 정당함은 그 걸림으로만.
- 비키기 후보: 덩이와 "선 채"(odom |v| < 0.02 m/s) 구간이 1.0 s 넘게 겹침(controller가 돌았는지는 따지지 않는다).
  정당함은 그 1 s 넘는 겹침 안의 걸림으로만.
- 걸린 레이: 나란히 min_rays개 이상인 줄에 든 레이만(closing_guard.caught_rays).
- 정당함: 그 셈에 드는 걸림 가운데 하나라도 (1) 다른 로봇(그 로봇 bag의 map -> odom -> base_footprint)이 내 라이다(내 bag의
  같은 사슬)에서 정면 +-60도 안 0.45 m 안이고 1 s 전보다 0.05 m 넘게 가까워졌거나 (2) 관제 bag의 /<pode>/vision/detections
  'person'(검출마다의 header stamp = 자리를 잰 스캔 시각. 검출은 그 시각의, 걸린 점은 걸린 때의 map 자세로 지도에 옮김,
  검출 시각이 걸림 0.5 s 전 ~ 0.1 s 뒤)이 지도에서 걸린 레이 점 0.3 m 안.
- 괜히 멈춘 것의 까닭(기록만, 덩이의 첫 걸림으로, 앞에서부터 처음 맞는 것): 스캔 끊김(기준 ~ 지금 사이 스캔 간격
  > 0.25 s) · 자기 몸(걸린 점이 모두 자기 몸 칸(+-1 칸) 위: 자기 몸 칸 = 로봇이 도는(|w| > 0.3) 동안에도
  base 좌표 1 cm 칸에 그 스캔의 20 % 넘게 점이 남는 base 중심 0.20 m 안 칸) ·
  제자리 회전(odom |w| > 0.3) · 벽 · 진열대(map_dist = 첫 걸림의 걸린 레이 점 가운데 지도 arena_v7_fine 점유 칸에 가장
  가까운 것의 거리 <= 0.05 m이고, 그 점들 가운데 몸에 가장 가까운 것이 0.15 m 안) · 그 밖.
- 덧붙여 적는 것(기록만): revealed = 걸린 레이 가운데 "서 있었다면 보일 거리"가 0.5 m보다 먼 비율(1 s 전 스캔에서 그
  자리에 아무 점도 없었다), old_view = 걸린 점을 1 s 전 라이다에서 본 방향의 빔이 무엇을 보았나(no_return ·
  saw_past · occluded · seen, 레이 다수결), peer_in_cone = 가장 가까운 다른 로봇이 정면 +-60도 0.45 m 안(가까워지지
  않아 정당하지 않은 경우 포함), map fit = 스캔 점 가운데 지도 점유 칸 0.05 m 안 비율(지도 · 자세가 맞는지 확인용).
"""
import json
import math
from collections import Counter
import sys
from bisect import bisect_left, bisect_right
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

sys.path.insert(0, str(Path(__file__).resolve().parent))
from closing_guard import ClosingGuard, ClosingParams, beam_index_table, rays_from_table  # noqa: E402

RUNS = {
    "1223_c1": ["pode1", "pode2"],
    "1223_c1b": ["pode1", "pode2"],
    "1223_c2": ["pode1", "pode2", "pode3"],
    "1223_c2b": ["pode2"],
    "1223_c2c": ["pode1", "pode2", "pode3"],
    "1223_c3": ["pode1", "pode2", "pode3"],  # 확인 전용(README 3.3절): 고르는 데 쓰지 않음
}
PC = {"1223_c1b": "pc_1223_c1b", "1223_c2c": "pc_1223_c2c", "1223_c3": "pc_1223_c3"}
P = ClosingParams()
# 기록만(반사실): 환경 변수 CG_DROP_NO_RETURN=1이면 돌아오지 않은 레이를 obs_max 점으로 넣지 않는다(판정 바깥의 비교용)
DROP_NO_RETURN = __import__("os").environ.get("CG_DROP_NO_RETURN") == "1"
# 기록만(반사실 V2 · V3): CG_PATH_Y=0.10이면 걸린 점이 몸 앞(base x > 0) · 길 안(|y| <= 0.10 m)일 때만 센다
PATH_Y = float(__import__("os").environ["CG_PATH_Y"]) if __import__("os").environ.get("CG_PATH_Y") else None
# 후보 B(README 3.3절): CG_MAP_MASK_M=0.05면 지금 스캔의 레이 끝점을 그 스캔 stamp의 map 자세로 지도에 옮겨, 지도 점유 칸에서
# 이 거리 안인 레이는 그 스캔의 판정에서 뺀다(쌓아 두는 레이는 그대로). 없으면 끔
MAP_MASK_M = float(__import__("os").environ["CG_MAP_MASK_M"]) if __import__("os").environ.get("CG_MAP_MASK_M") else None
CMD_FWD, STAND_V, DODGE_S, CMD_FRESH = 0.01, 0.02, 1.0, 0.5
PEER_HALF, PEER_R, PEER_CLOSER, PEER_LOOK = 60.0, 0.45, 0.05, 1.0
PERSON_R, PERSON_BEFORE, PERSON_AFTER = 0.3, 0.5, 0.1
# 자기 몸 점: 도는 동안(|w| > 0.3)의 스캔 20 % 넘게 점이 남는 base 좌표 1 cm 칸. 곧게 갈 때만 보면 벽을 따라가는
# 동안 옆벽이 같은 칸에 남아 섞이므로(첫 시도에서 y = -0.105 줄이 20 ~ 22 %로 섞임) 도는 스캔만 쓴다.
SELF_PERSIST, SELF_CELL, SELF_TURN_W = 0.2, 0.01, 0.3
SELF_R, TURN_W, GAP_S, WALL_ON, WALL_NEAR = 0.20, 0.3, 0.25, 0.05, 0.15
REVEAL_M = 0.5  # 기록만: 걸린 레이의 "서 있었다면 보일 거리"가 이보다 멀면 1 s 전에 안 보이던 면(가림에서 드러남)
FOOT = (0.040, -0.076, 0.056)  # 앞, 뒤(음수), 옆 반폭(base 중심에서 m)


def tsec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    x, y, th = a
    return (x + b[0] * math.cos(th) - b[1] * math.sin(th), y + b[0] * math.sin(th) + b[1] * math.cos(th),
            wrap(th + b[2]))


def open_bag(d):
    import rosbag2_py as rb
    r = rb.SequentialCompressionReader()
    r.open(rb.StorageOptions(uri=str(d), storage_id="mcap"), rb.ConverterOptions("", ""))
    return r, {t.name: t.type for t in r.get_all_topics_and_types()}


class Track:
    """(t, x, y, yaw) 열. at()은 선형 보간(yaw는 짧은 쪽), hold()는 t 직전 값."""

    def __init__(self, rows):
        rows.sort()
        self.t = [r[0] for r in rows]
        self.v = rows

    def at(self, t, max_gap=0.5):
        i = bisect_left(self.t, t)
        if i < len(self.t) and self.t[i] == t:
            return self.v[i][1:]
        if i == 0 or i == len(self.t):
            return None
        a, b = self.v[i - 1], self.v[i]
        if b[0] - a[0] > max_gap:
            return None
        f = (t - a[0]) / (b[0] - a[0])
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap(a[3] + f * wrap(b[3] - a[3])))

    def hold(self, t):
        i = bisect_right(self.t, t)
        return self.v[i - 1][1:] if i else None


def read_robot(d, pode):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r, ty = open_bag(d)
    want = [f"/{pode}/{s}" for s in ("scan", "tf", "tf_static", "odom", "cmd_vel", "state")]
    r.set_filter(__import__("rosbag2_py").StorageFilter(topics=[w for w in want if w in ty]))
    msg = {t: get_message(ty[t]) for t in want if t in ty}
    static, odom_tf, map_tf, scans, odom, cmd, state = {}, [], [], [], [], [], []
    first_ns = None
    while r.has_next():
        topic, raw, ns = r.read_next()
        first_ns = ns if first_ns is None else min(first_ns, ns)
        m = deserialize_message(raw, msg[topic])
        rt = ns * 1e-9
        name = topic.rsplit("/", 1)[1]
        if name == "tf_static":
            for x in m.transforms:
                static[x.child_frame_id] = (x.header.frame_id, (x.transform.translation.x,
                                            x.transform.translation.y, yaw_of(x.transform.rotation)))
        elif name == "tf":
            for x in m.transforms:
                row = (tsec(x.header.stamp), x.transform.translation.x, x.transform.translation.y,
                       yaw_of(x.transform.rotation))
                if x.header.frame_id == "odom" and x.child_frame_id == "base_footprint":
                    odom_tf.append(row)
                elif x.header.frame_id == "map" and x.child_frame_id == "odom":
                    map_tf.append(row)
        elif name == "scan":
            scans.append((rt, tsec(m.header.stamp), m.header.frame_id, m.angle_min, m.angle_increment,
                          m.range_min, m.range_max, np.asarray(m.ranges, dtype=np.float32)))
        elif name == "odom":
            odom.append((rt, m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif name == "cmd_vel":
            cmd.append((rt, m.linear.x, m.angular.z))
        elif name == "state":
            state.append((rt, m.state))
    scans.sort(key=lambda s: s[0])
    odom.sort()
    cmd.sort()
    state.sort()
    return dict(static=static, odom_tf=Track(odom_tf), map_tf=Track(map_tf), scans=scans, odom=odom,
                cmd=cmd, state=state, first=first_ns * 1e-9 if first_ns else 0.0)


def chain(static, child, parent="base_footprint"):
    """parent -> child 2D 변환(tf_static 사슬)."""
    path = []
    f = child
    while f != parent:
        if f not in static:
            raise KeyError(f"no static path {parent} -> {child}")
        p, tr = static[f]
        path.append(tr)
        f = p
    out = (0.0, 0.0, 0.0)
    for tr in reversed(path):
        out = compose(out, tr)
    return out


def read_persons(pc_dir):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r, ty = open_bag(pc_dir)
    topics = [t for t in ty if t.endswith("/vision/detections")]
    r.set_filter(__import__("rosbag2_py").StorageFilter(topics=topics))
    out = {}
    while r.has_next():
        topic, raw, ns = r.read_next()
        m = deserialize_message(raw, get_message(ty[topic]))
        pode = topic.strip("/").split("/")[0]
        for d in m.detections:
            if any(h.hypothesis.class_id == "person" for h in d.results):
                # 자리를 잰 때 = 검출마다의 header stamp(detector.py detections_msg: 스캔 시각, 없으면 묶음 stamp)
                st = tsec(d.header.stamp) or tsec(m.header.stamp)
                if st > 0:
                    out.setdefault(pode, []).append((st, d.bbox.center.position.x, d.bbox.center.position.y))
    for v in out.values():
        v.sort()
    return out


class Grid:
    def __init__(self, yaml_path):
        meta = {}
        for line in Path(yaml_path).read_text().splitlines():
            if ":" in line and not line.strip().startswith("#"):
                k, v = line.split(":", 1)
                meta[k.strip()] = v.strip()
        self.res = float(meta["resolution"])
        self.ox, self.oy = [float(s) for s in meta["origin"].strip("[]").split(",")[:2]]
        raw = (Path(yaml_path).parent / meta["image"]).read_bytes()
        parts = raw.split(maxsplit=4)
        w, h = int(parts[1]), int(parts[2])
        img = np.frombuffer(parts[4][: w * h], dtype=np.uint8).reshape(h, w)[::-1]  # 행 0 = 아래(y 작은 쪽)
        occ = img < 128  # trinary: 검정 = 점유
        self.dist = distance_transform_edt(~occ) * self.res
        self.h, self.w = h, w

    def dist_at(self, x, y):
        i = np.floor((np.asarray(y) - self.oy) / self.res).astype(int)
        j = np.floor((np.asarray(x) - self.ox) / self.res).astype(int)
        ok = (i >= 0) & (i < self.h) & (j >= 0) & (j < self.w)
        out = np.full(np.shape(i), np.inf)
        out[ok] = self.dist[i[ok], j[ok]]
        return out


def foot_dist(px, py):
    """base 좌표 점에서 몸 사각형까지 거리."""
    dx = np.maximum(np.maximum(FOOT[1] - px, px - FOOT[0]), 0.0)
    dy = np.maximum(np.abs(py) - FOOT[2], 0.0)
    return np.hypot(dx, dy)


class Lookup:
    def __init__(self, rows):
        self.rows = rows
        self.t = [r[0] for r in rows]

    def last(self, t, fresh=None):
        i = bisect_right(self.t, t)
        if not i:
            return None
        r = self.rows[i - 1]
        return r if fresh is None or t - r[0] <= fresh else None

    def between(self, a, b):
        return self.rows[bisect_right(self.t, a): bisect_right(self.t, b)]


def map_pose(rb, t, lidar=False):
    o = rb["odom_tf"].at(t)
    m = rb["map_tf"].hold(t)
    if o is None or m is None:
        return None
    p = compose(m, o)
    return compose(p, rb["lidar"]) if lidar else p


def map_mask(rb, st, rays, grid, mask_m):
    """후보 B: 유한한 레이 k의 끝점(라이다 원점에서 base 기준 -180 + k 도)을 stamp st의 map 자세(AMCL map -> odom ∘
    odom -> base)로 지도에 옮겨 grid.dist_at <= mask_m이면 참. map 자세가 없으면 None(가리지 않음)."""
    mb = map_pose(rb, st)
    if mb is None:
        return None
    lid = rb["lidar"]
    r = np.asarray(rays, dtype=np.float64)
    th = np.radians(-180.0 + np.arange(r.size) * 360.0 / r.size)
    ok = np.isfinite(r)
    rr = np.where(ok, r, 0.0)
    mx, my = to_map(mb, lid[0] + rr * np.cos(th), lid[1] + rr * np.sin(th))
    return ok & (grid.dist_at(mx, my) <= mask_m)


def replay_robot(rb, pode, grid=None, mask_m=None, record=None):
    """record(기록만, 시험 자료 만들기): 넣은 스캔마다 record(수신 시각, stamp, rays, x, y, yaw, mask, hit)를 부른다."""
    lid = chain(rb["static"], rb["scans"][0][2])
    rb["lidar"] = lid
    g = ClosingGuard(P, keep_nan=DROP_NO_RETURN, path_y=PATH_Y, lidar_xy=(lid[0], lid[1]))
    table, shape = None, None
    hits, tf_miss = [], 0
    mask_stat = dict(scans=0, no_pose=0, masked_rays=0)
    stamps = []
    raw = {}  # 최근 스캔의 원래 빔(stamp -> ranges, rmin, rmax, 빔 표)
    self_pts = []  # 스캔마다 base 중심 0.20 m 안 점(base 좌표)과 그때 움직였는지
    odl = Lookup(rb["odom"])
    n_scans = 0
    for rt, st, frame, amin, inc, rmin, rmax, ranges in rb["scans"]:
        n_scans += 1
        if shape != (ranges.size, amin, inc):
            shape = (ranges.size, amin, inc)
            table = beam_index_table(ranges.size, amin, inc, lid[2])
        # 자기 몸 점(0.20 m 안): 원래 빔 그대로
        r64 = ranges.astype(np.float64)
        ok = np.isfinite(r64) & (r64 >= rmin) & (r64 <= rmax)
        a = lid[2] + amin + np.arange(ranges.size) * inc
        bx = lid[0] + r64 * np.cos(a)
        by = lid[1] + r64 * np.sin(a)
        d0 = np.hypot(bx, by)
        sel = ok & (d0 < SELF_R)
        ov = odl.last(rt)
        moving = bool(ov and abs(ov[2]) > SELF_TURN_W)
        self_pts.append((moving, np.c_[bx[sel], by[sel]]))
        rays = rays_from_table(ranges, table, rmin, rmax, bad_value=np.nan if DROP_NO_RETURN else None)
        o = rb["odom_tf"].at(st)
        if o is None:
            tf_miss += 1
            continue
        lp = compose(o, lid)
        stamps.append(st)
        raw[st] = (ranges, rmin, rmax, table)
        while len(raw) > 40:
            raw.pop(next(iter(raw)))
        mask = None
        if mask_m is not None:
            mask = map_mask(rb, st, rays, grid, mask_m)
            mask_stat["scans"] += 1
            if mask is None:
                mask_stat["no_pose"] += 1
            else:
                mask_stat["masked_rays"] += int(mask.sum())
        hit = g.add_scan(rays, lp[0], lp[1], o[2], st, rt, mask)
        if record is not None:
            record(rt, st, rays, lp[0], lp[1], o[2], mask, hit)
        if hit:
            ref = g.history[0]
            cur = g.history[-1]
            idx = g.last_judge
            k0 = bisect_left(stamps, ref.stamp)
            gaps = np.diff(stamps[k0:]) if len(stamps) - k0 > 1 else np.array([0.0])
            th = np.radians(-180.0 + idx)
            px = lid[0] + cur.rays[idx] * np.cos(th)
            py = lid[1] + cur.rays[idx] * np.sin(th)
            hits.append(dict(t=rt, stamp=st, idx=idx.tolist(), r=cur.rays[idx].astype(float).round(3).tolist(),
                             still=np.minimum(g.last_still[idx], 99.0).round(3).tolist(),
                             px=px.tolist(), py=py.tolist(), max_gap=float(gaps.max()),
                             ref_age=float(cur.stamp - ref.stamp),
                             old_view=old_view(raw.get(ref.stamp), ref, cur, idx)))
    rb["mask_stat"] = mask_stat
    return hits, tf_miss, self_returns(self_pts)


def self_returns(self_pts):
    """자기 몸 점: 로봇이 도는 동안에도 base 좌표의 같은 1 cm 칸에 스캔의 SELF_PERSIST 넘게 남는 점.
    (주변 물체는 움직이면 base 좌표에서 흘러가므로 남지 않는다.) 움직인 스캔이 없으면 판단하지 않는다."""
    mov = [p for m, p in self_pts if m]
    out = dict(scans=len(self_pts), moving_scans=len(mov), cells=[], frac_all=None, frac_moving=None,
               bearing_deg=None, dist_m=None)
    if not mov:
        return out
    counts = {}
    for p in mov:
        for c in set(map(tuple, np.floor(p / SELF_CELL).astype(int).tolist())):
            counts[c] = counts.get(c, 0) + 1
    cells = sorted(c for c, n in counts.items() if n > SELF_PERSIST * len(mov))
    out["cells"] = [[c[0], c[1], round(counts[c] / len(mov), 3)] for c in cells]
    if not cells:
        out["frac_all"] = out["frac_moving"] = 0.0
        return out
    cs = set(cells)

    def own(p):
        return np.array([tuple(c) in cs for c in np.floor(p / SELF_CELL).astype(int).tolist()], dtype=bool) \
            if len(p) else np.zeros(0, dtype=bool)
    hit_all = hit_mov = 0
    brg, dist = [], []
    for m, p in self_pts:
        k = own(p)
        if k.any():
            hit_all += 1
            hit_mov += m
            q = p[k]
            brg.extend(np.degrees(np.arctan2(q[:, 1], q[:, 0])).tolist())
            dist.extend(np.hypot(q[:, 0], q[:, 1]).tolist())
    out["frac_all"] = round(hit_all / len(self_pts), 3)
    out["frac_moving"] = round(hit_mov / len(mov), 3)
    b = np.array(brg)
    # 뒤쪽(+-180)을 걸치면 0~360으로 본다
    if b.size and (b.max() - b.min()) > 180:
        b = np.mod(b, 360.0)
    out["bearing_deg"] = [round(float(np.percentile(b, 1)), 1), round(float(np.percentile(b, 99)), 1),
                          round(float(b.min()), 1), round(float(b.max()), 1)]
    out["dist_m"] = [round(float(np.percentile(dist, 1)), 3), round(float(np.percentile(dist, 99)), 3),
                     round(float(min(dist)), 3), round(float(max(dist)), 3)]
    return out


def old_view(rw, ref, cur, idx):
    """걸린 레이의 지금 점을 1 s 전(기준) 라이다에서 보면 그 방향 빔은 무엇을 보았나(기록만).
    no_return: 그 빔이 돌아오지 않음, saw_past: 그 점보다 3 cm 넘게 멀리 봄(그 자리에 없었다),
    occluded: 3 cm 넘게 가까운 것에 가림, seen: 그 자리에 보였음."""
    if rw is None:
        return None
    ranges, rmin, rmax, table = rw
    out = []
    for i in idx:
        th = cur.yaw + math.radians(-180.0 + i)
        x = cur.x + float(cur.rays[i]) * math.cos(th) - ref.x
        y = cur.y + float(cur.rays[i]) * math.sin(th) - ref.y
        d = math.hypot(x, y)
        k = int(np.rint((math.atan2(y, x) - ref.yaw + math.pi) * (180.0 / math.pi))) % 360
        b = table[k]
        r = float(ranges[b]) if b >= 0 else math.inf
        if not math.isfinite(r) or r < rmin or r > rmax:
            out.append("no_return")
        elif r > d + 0.03:
            out.append("saw_past")
        elif r < d - 0.03:
            out.append("occluded")
        else:
            out.append("seen")
    return Counter(out).most_common(1)[0][0]


def episodes(hits):
    out = []
    for h in hits:
        if out and h["t"] <= out[-1]["hits"][-1]["t"] + P.hold_s + 1e-6:
            out[-1]["hits"].append(h)
        else:
            out.append(dict(hits=[h]))
    for e in out:
        e["t0"] = e["hits"][0]["t"]
        e["t1"] = e["hits"][-1]["t"] + P.hold_s
    return out


def stand_intervals(odom):
    out, start, last = [], None, None
    for t, v, _ in odom:
        if abs(v) < STAND_V:
            start = t if start is None else start
        elif start is not None:
            out.append((start, t))
            start = None
        last = t
    if start is not None:
        out.append((start, last))
    return out


def move_time(odom):
    return sum(min(b[0] - a[0], CMD_FRESH) for a, b in zip(odom, odom[1:]) if abs(a[1]) >= STAND_V)


def fwd_intervals(cmd):
    """전진 명령 구간: 전진 > CMD_FWD인 cmd_vel을 받은 때부터 다음 cmd_vel 또는 CMD_FRESH 뒤까지."""
    out = []
    for a, b in zip(cmd, cmd[1:] + [None]):
        if a[1] > CMD_FWD:
            end = a[0] + CMD_FRESH if b is None else min(b[0], a[0] + CMD_FRESH)
            if out and a[0] <= out[-1][1] + 1e-9:
                out[-1] = (out[-1][0], max(out[-1][1], end))
            else:
                out.append((a[0], end))
    return out


def inside(t, ivs):
    return any(a <= t <= b for a, b in ivs)


def overlap_s(a, b, ivs):
    return sum(max(0.0, min(b, y) - max(a, x)) for x, y in ivs)


def stop_eval(e, fwd_ivs):
    """멈춤 = 덩이의 걸림 가운데 하나라도 전진 명령 구간 안. 멈춘 시간 = 덩이와 전진 구간의 겹침.
    정당함은 전진 구간 안의 걸림으로만 본다."""
    hits = [h for h in e["hits"] if inside(h["t"], fwd_ivs)]
    stop = bool(hits)
    return dict(stop=stop, stop_s=overlap_s(e["t0"], e["t1"], fwd_ivs) if stop else 0.0, hits=hits)


def dodge_eval(e, stands):
    """비키기 후보 = 덩이와 선 채 구간의 겹침 > DODGE_S. 정당함은 그 긴 겹침 안의 걸림으로만 본다."""
    segs = [(max(e["t0"], a), min(e["t1"], b)) for a, b in stands]
    ov = max([y - x for x, y in segs] + [0.0])
    long_segs = [(x, y) for x, y in segs if y - x > DODGE_S]
    hits = [h for h in e["hits"] if inside(h["t"], long_segs)]
    return dict(dodge=bool(long_segs), overlap=ov, hits=hits)


def to_map(pose, px, py):
    px, py = np.asarray(px, dtype=float), np.asarray(py, dtype=float)
    c, s_ = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + px * c - py * s_, pose[1] + px * s_ + py * c


def person_reason(hit_pose, px, py, dets):
    """dets: (검출 자리를 잰 때의 로봇 map 자세, base x, y) 목록. 걸린 점(base)은 걸린 때 map 자세로, 검출은 잰 때
    map 자세로 지도에 옮겨 견준다. 사람이 걸린 점에서 PERSON_R 안이면 이유 글."""
    hx, hy = to_map(hit_pose, px, py)
    for det_pose, x, y in dets:
        dx, dy = to_map(det_pose, x, y)
        dd = float(np.min(np.hypot(hx - dx, hy - dy)))
        if dd <= PERSON_R:
            return f"person d={dd:.2f}"
    return None


def analyse_run(run, bags, grid, out_dir):
    robots = {p: read_robot(bags / f"{p}_{run}", p) for p in RUNS[run]}
    persons = read_persons(bags / PC[run]) if run in PC else None
    results = {}
    for pode, rb in robots.items():
        hits, tf_miss, selfp = replay_robot(rb, pode, grid, MAP_MASK_M)
        own_cells = set((c[0], c[1]) for c in selfp["cells"])
        cmd = Lookup(rb["cmd"])
        od = Lookup(rb["odom"])
        stl = Lookup(rb["state"])
        stands = stand_intervals(rb["odom"])
        eps = episodes(hits)
        fwd_ivs = fwd_intervals(rb["cmd"])
        mine = persons.get(pode, []) if persons is not None else []
        mine_t = [d[0] for d in mine]

        def justify(h):
            """걸림 하나의 정당함(이유 글 또는 None)과 그때 가장 가까운 다른 로봇."""
            why, near = None, None
            me = map_pose(rb, h["stamp"], lidar=True)
            me0 = map_pose(rb, h["stamp"] - PEER_LOOK, lidar=True)
            mb = map_pose(rb, h["stamp"])
            if me is None or mb is None:
                return None, None
            for other, ob in robots.items():
                if other == pode:
                    continue
                op = map_pose(ob, h["stamp"])
                op0 = map_pose(ob, h["stamp"] - PEER_LOOK)
                if op is None:
                    continue
                d = math.hypot(op[0] - me[0], op[1] - me[1])
                brg = math.degrees(wrap(math.atan2(op[1] - me[1], op[0] - me[0]) - mb[2]))
                if near is None or d < near[1]:
                    near = (other, round(d, 3), round(brg, 1))
                if why is None and op0 is not None and me0 is not None and abs(brg) <= PEER_HALF and d <= PEER_R:
                    d0 = math.hypot(op0[0] - me0[0], op0[1] - me0[1])
                    if d0 - d > PEER_CLOSER:
                        why = f"robot {other} d={d:.2f} brg={brg:.0f} closer={d0 - d:.2f}"
            if why is None and mine:
                lo = bisect_left(mine_t, h["stamp"] - PERSON_BEFORE)
                hi = bisect_right(mine_t, h["stamp"] + PERSON_AFTER)
                dets = []
                for st, x, y in mine[lo:hi]:
                    dp = map_pose(rb, st)
                    if dp is not None:
                        dets.append((dp, x, y))
                why = person_reason(mb, h["px"], h["py"], dets) if dets else None
            return why, near

        events = []
        for e in eps:
            se = stop_eval(e, fwd_ivs)
            de = dodge_eval(e, stands)
            fwd, dodge, overlap = se["stop"], de["dodge"], de["overlap"]
            memo = {}

            def reason(h):
                if id(h) not in memo:
                    memo[id(h)] = justify(h)
                return memo[id(h)]
            # 정당함은 그 셈에 드는 걸림으로만(멈춤: 전진 구간 안, 비키기 후보: 1 s 넘는 선 채 겹침 안)
            why = next((reason(h)[0] for h in se["hits"] if reason(h)[0]), None)
            dodge_why = next((reason(h)[0] for h in de["hits"] if reason(h)[0]), None)
            # 기록만: 가장 가까운 다른 로봇은 덩이의 모든 걸림 가운데 가장 가까운 것
            peer_near = min((reason(h)[1] for h in e["hits"] if reason(h)[1]), key=lambda x: x[1], default=None)
            h0 = e["hits"][0]
            o = od.last(h0["t"])
            v, w = (o[1], o[2]) if o else (float("nan"), float("nan"))
            c = cmd.last(h0["t"], CMD_FRESH)
            s = stl.last(h0["t"])
            # 까닭(괜히 멈춘 것에만 쓰지만 모두 적는다)
            px, py = np.array(h0["px"]), np.array(h0["py"])
            mb = map_pose(rb, h0["stamp"])
            wall_d = None
            if mb is not None:
                mx = mb[0] + px * math.cos(mb[2]) - py * math.sin(mb[2])
                my = mb[1] + px * math.sin(mb[2]) + py * math.cos(mb[2])
                wall_d = float(np.min(grid.dist_at(mx, my)))
            fd = float(np.min(foot_dist(px, py)))
            if max(hh["max_gap"] for hh in e["hits"]) > GAP_S:
                cause = "scan_gap"
            elif own_cells and all(
                    any((int(math.floor(a / SELF_CELL)) + i, int(math.floor(b / SELF_CELL)) + j) in own_cells
                        for i in (-1, 0, 1) for j in (-1, 0, 1)) for a, b in zip(px, py)):
                cause = "self_return"
            elif abs(w) > TURN_W:
                cause = "turn_in_place"
            elif wall_d is not None and wall_d <= WALL_ON and fd <= WALL_NEAR:
                cause = "wall_shelf"
            else:
                cause = "other"
            events.append(dict(
                t0=round(e["t0"] - rb["first"], 2), dur=round(e["t1"] - e["t0"], 2), n_hits=len(e["hits"]),
                stop=fwd, stop_s=round(se["stop_s"], 2), dodge=dodge, stand_overlap=round(overlap, 2),
                justified=why, dodge_justified=dodge_why,
                bearings=[i - 180 for i in h0["idx"]], ranges=h0["r"], v=round(v, 3), w=round(w, 3),
                cmd_v=round(c[1], 3) if c else None, state=s[1] if s else None, peer=peer_near,
                map_dist=None if wall_d is None else round(wall_d, 3), foot_dist=round(fd, 3),
                max_gap=round(max(hh["max_gap"] for hh in e["hits"]), 3), cause=cause,
                still=h0["still"], revealed=round(float(np.mean(np.array(h0["still"]) > REVEAL_M)), 2),
                old_view=h0["old_view"], peer_in_cone=bool(peer_near and abs(peer_near[2]) <= PEER_HALF and peer_near[1] <= PEER_R)))
        stops = [x for x in events if x["stop"]]
        bad = [x for x in stops if not x["justified"]]
        dodges = [x for x in events if x["dodge"]]
        res = dict(run=run, robot=pode, scans=len(rb["scans"]), tf_miss=tf_miss, hits=len(hits),
                   episodes=len(events), fwd_s=round(sum(b - a for a, b in fwd_intervals(rb["cmd"])), 1),
                   cmd_msgs=len(rb["cmd"]), odom_move_s=round(move_time(rb["odom"]), 1),
                   bag_s=round(rb["scans"][-1][0] - rb["first"], 1) if rb["scans"] else 0.0,
                   stops=len(stops), justified_stops=len(stops) - len(bad), unjustified_stops=len(bad),
                   unjustified_stop_s=round(sum(x["stop_s"] for x in bad), 2),
                   dodge_candidates=len(dodges),
                   unjustified_dodges=sum(1 for x in dodges if not x["dodge_justified"]),
                   peers_known=sorted(o for o in robots if o != pode), persons_known=persons is not None,
                   lidar=[round(x, 4) for x in rb["lidar"]], events=events, self_points=selfp,
                   variant=dict(drop_no_return=DROP_NO_RETURN, map_mask_m=MAP_MASK_M, path_y=PATH_Y),
                   mask_stat=rb["mask_stat"] if MAP_MASK_M is not None else None)
        results[pode] = res
        write_outputs(res, out_dir)
    # 지도 맞는지: 모든 스캔 점 가운데 지도 점유 칸 0.05 m 안 비율(로봇마다 스캔 50개 표본)
    for pode, rb in robots.items():
        near, tot = 0, 0
        lid = rb["lidar"]
        for s in rb["scans"][:: max(1, len(rb["scans"]) // 50)]:
            mp = map_pose(rb, s[1], lidar=True)
            if mp is None:
                continue
            r = s[7].astype(np.float64)
            a = mp[2] + s[3] + np.arange(r.size) * s[4]
            ok = np.isfinite(r) & (r >= s[5]) & (r <= min(s[6], 2.0))
            d = grid.dist_at(mp[0] + r[ok] * np.cos(a[ok]), mp[1] + r[ok] * np.sin(a[ok]))
            near += int(np.sum(d <= WALL_ON))
            tot += int(ok.sum())
        results[pode]["map_fit"] = round(near / tot, 3) if tot else None
        write_outputs(results[pode], out_dir)
    return results


def write_outputs(res, out_dir):
    name = f"{res['run']}_{res['robot']}"
    slim = dict(res)
    slim["self_returns"] = slim.pop("self_points")
    (out_dir / f"{name}.json").write_text(json.dumps(slim, indent=1, ensure_ascii=False), newline="\n")
    lines = [f"# {name}: scans {res['scans']} (tf miss {res['tf_miss']}), hits {res['hits']}, "
             f"episodes {res['episodes']}, forward {res['fwd_s']} s of {res['bag_s']} s "
             f"(cmd_vel msgs {res['cmd_msgs']}, odom moving {res['odom_move_s']} s)",
             f"stops {res['stops']} (justified {res['justified_stops']}, unjustified {res['unjustified_stops']}, "
             f"{res['unjustified_stop_s']} s), dodge candidates {res['dodge_candidates']} "
             f"(unjustified {res['unjustified_dodges']}), peers {res['peers_known']}, persons {res['persons_known']}, "
             f"map fit {res.get('map_fit')}",
             "t0\tdur\thits\tstop\tstop_s\tdodge\tstand\tjustified\tdodge_justified\tcause\tbearings\tranges\tv\tw\tcmd_v\tstate\tpeer\t"
             "map_d\tfoot_d\tmax_gap\trevealed\told_view\tpeer_in_cone\tstill"]
    for e in res["events"]:
        lines.append("\t".join(str(x) for x in (
            e["t0"], e["dur"], e["n_hits"], int(e["stop"]), e["stop_s"], int(e["dodge"]), e["stand_overlap"],
            e["justified"] or "-", e["dodge_justified"] or "-",
            e["cause"], e["bearings"], e["ranges"], e["v"], e["w"], e["cmd_v"], e["state"], e["peer"], e["map_dist"],
            e["foot_dist"], e["max_gap"], e["revealed"], e["old_view"], int(e["peer_in_cone"]), e["still"])))
    (out_dir / f"{name}.txt").write_text("\n".join(lines) + "\n", newline="\n")


def main():
    bags, grid_yaml, out_dir = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
    only = sys.argv[4:] or list(RUNS)
    out_dir.mkdir(parents=True, exist_ok=True)
    grid = Grid(grid_yaml)
    allres = {}
    for run in only:
        res = analyse_run(run, bags, grid, out_dir)
        for pode, r in res.items():
            print(f"{run} {pode}: fwd {r['fwd_s']} s, hits {r['hits']}, episodes {r['episodes']}, stops {r['stops']} "
                  f"(unjust {r['unjustified_stops']}, {r['unjustified_stop_s']} s), dodge {r['dodge_candidates']} "
                  f"(unjust {r['unjustified_dodges']}), tf miss {r['tf_miss']}, map fit {r.get('map_fit')}", flush=True)
            allres[f"{run}_{pode}"] = {k: v for k, v in r.items() if k not in ("events", "self_points")}
    (out_dir / "all.json").write_text(json.dumps(allres, indent=1), newline="\n")


if __name__ == "__main__":
    main()
