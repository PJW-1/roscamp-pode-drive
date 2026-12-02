"""12-02 분석 스크립트가 같이 쓰는 bag 읽기 · 자세 보간 · 구간 나누기.
bag 위치: 환경 변수 MPPI_AB_BAGS(풀어 둔 폴더) 또는 ../robot/pode2(옆에 푼 경우).
시각은 모두 bag 수신 시각(로봇 시계, 초)이다. cmd_vel · compute_ms에는 header가 없어서다.
"""
from __future__ import annotations

import bisect
import math
import os
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
BAGS = Path(os.environ.get("MPPI_AB_BAGS", HERE.parent / "robot" / "pode2"))
NS = "/pode2"
O_OUT = (0.18, 0.62)
E3 = (0.64, 0.24)


def read(tag: str, want: set[str]) -> dict[str, list]:
    return read_path(BAGS / tag, want)


def topics_of(path: Path) -> set[str]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    return {t.name for t in r.get_all_topics_and_types()}


def read_path(path: Path, want: set[str]) -> dict[str, list]:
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


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Poses:
    """map→base_footprint = (tf의 map→odom, 직전 값) ∘ (odom, 선형 보간). 시각은 수신 시각.
    source="amcl"이면 map→odom을 amcl_pose 수신 때마다 amcl 자세 ∘ (그 시각 odom 자세)⁻¹로 만든다."""

    def __init__(self, bag: dict[str, list], ns: str = NS, tf_topic: str | None = None, source: str = "tf"):
        odom = bag[f"{ns}/odom"]
        if not odom:
            raise ValueError(f"{ns}/odom 메시지가 없다")
        self.ot = np.array([t for t, _ in odom])
        self.ox = np.array([m.pose.pose.position.x for _, m in odom])
        self.oy = np.array([m.pose.pose.position.y for _, m in odom])
        self.oyaw = np.unwrap([yaw_of(m.pose.pose.orientation) for _, m in odom])
        self.ov = np.array([m.twist.twist.linear.x for _, m in odom])
        self.ow = np.array([m.twist.twist.angular.z for _, m in odom])
        mo = []
        if source == "tf":
            tf_topic = tf_topic or f"{ns}/tf"
            for t, m in bag[tf_topic]:
                for x in m.transforms:
                    if x.header.frame_id == "map" and x.child_frame_id == "odom":
                        tr = x.transform
                        mo.append((t, tr.translation.x, tr.translation.y, yaw_of(tr.rotation)))
            if not mo:
                raise ValueError(f"{tf_topic}에 map→odom 변환이 없다")
        elif source == "amcl":
            for t, m in bag[f"{ns}/amcl_pose"]:
                p = m.pose.pose
                ax, ay, ayaw = p.position.x, p.position.y, yaw_of(p.orientation)
                ox, oy, oth = self.odom_pose(t)
                myaw = ayaw - oth
                c, s = math.cos(myaw), math.sin(myaw)
                mo.append((t, ax - (c * ox - s * oy), ay - (s * ox + c * oy), wrap(myaw)))
            if not mo:
                raise ValueError(f"{ns}/amcl_pose 메시지가 없다")
        else:
            raise ValueError(f"source는 tf 또는 amcl: {source}")
        mo.sort()
        self.mt = [a[0] for a in mo]
        self.mo = mo

    def odom_pose(self, t: float) -> tuple[float, float, float]:
        return (float(np.interp(t, self.ot, self.ox)), float(np.interp(t, self.ot, self.oy)),
                float(np.interp(t, self.ot, self.oyaw)))

    def map_pose(self, t: float) -> tuple[float, float, float]:
        i = max(0, bisect.bisect_right(self.mt, t) - 1)
        _, mx, my, myaw = self.mo[i]
        x, y, th = self.odom_pose(t)
        c, s = math.cos(myaw), math.sin(myaw)
        return mx + c * x - s * y, my + s * x + c * y, wrap(myaw + th)


def path_xy(msg) -> np.ndarray:
    return np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])


def goal_of(msg) -> tuple[float, float, float]:
    p = msg.poses[-1].pose
    return p.position.x, p.position.y, yaw_of(p.orientation)


def legs(plans: list, t_end: float) -> list[dict]:
    """plan_kept의 goal(끝 점)이 바뀌는 곳으로 구간을 나눈다. 끝은 다음 구간의 첫 경로(마지막은 t_end)."""
    out: list[dict] = []
    for t, m in plans:
        g = goal_of(m)
        if not out or math.hypot(g[0] - out[-1]["goal"][0], g[1] - out[-1]["goal"][1]) > 0.05:
            out.append({"t0": t, "goal": g, "plans": []})
        out[-1]["plans"].append((t, m))
    for a, b in zip(out, out[1:]):
        a["t1"] = b["t0"]
    if out:
        out[-1]["t1"] = t_end
    for k, leg in enumerate(out):
        name = "A" if math.hypot(leg["goal"][0] - O_OUT[0], leg["goal"][1] - O_OUT[1]) < 0.05 else "B"
        leg["name"] = f"{k // 2 + 1}{name}"
    return out


def seg_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    """점 p에서 선분 ab까지 거리와 부호(왼쪽 +)."""
    d = b - a
    L2 = float(d @ d)
    u = 0.0 if L2 == 0 else max(0.0, min(1.0, float((p - a) @ d) / L2))
    q = a + u * d
    cross = d[0] * (p[1] - a[1]) - d[1] * (p[0] - a[0])
    return float(np.hypot(*(p - q))), (1.0 if cross >= 0 else -1.0)


def cross_track(path: np.ndarray, p: tuple[float, float]) -> float:
    """경로 꺾은선에서 가장 가까운 거리(부호: 진행 방향 왼쪽 +)."""
    pp = np.array(p)
    best = (1e9, 1.0)
    for a, b in zip(path, path[1:]):
        r = seg_dist(pp, a, b)
        if r[0] < best[0]:
            best = r
    return best[0] * best[1]
