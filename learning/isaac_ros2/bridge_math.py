"""robot_bridge.py(Windows)와 drive_check.py(WSL)가 함께 쓰는 계산. 표준 라이브러리만 쓴다.

좌표: 임시 경기장은 안쪽 왼아래 모서리가 (0, 0)이고 단위는 m다. 자세는 (x, y, yaw rad)이고 base_footprint 기준이다.
"""

import math

WHEEL_RADIUS = 0.028  # m, learning/goal_reach/task_spec.py RobotGeometry와 같음(시험이 확인)
WHEEL_SEPARATION = 0.0961
MAX_ACCEL = 2.0  # m/s^2와 rad/s^2, Gazebo 모델(pode_sim.urdf.xacro)의 DiffDrive 값
WHEEL_JOINTS = ("l_wheel_joint", "r_wheel_joint")

# (부모, 자식, xyz, yaw). 제조사 URDF 값. 라이다는 뒤를 보고 달려 있다(yaw 180도)
STATIC_TF = (
    ("base_footprint", "base_link", (0.0, 0.0, 0.028), 0.0),
    ("base_link", "rplidar_mount", (-0.017, 0.0, 0.067), 0.0),
    ("rplidar_mount", "rplidar_link", (0.0, 0.0, 0.030), math.pi),
)
LIDAR_IN_BASE = (-0.017, 0.0, 0.097)  # base_link에서 본 라이다 중심
# 바퀴 충돌 모양: Gazebo 모델(fleet_gz_sim/pode_model.py의 real)과 같음(시험이 확인). 바닥에는 얇은 원판만 닿고,
# 고리는 반지름이 조금 작아 바닥에 닿지 않으면서 몸 옆 폭을 실물(0.112 m)로 만든다
WHEEL_JOINT_Y, WHEEL_OUTER_Y = 0.04055, 0.056  # base_link에서 본 바퀴 관절과 바퀴 바깥면
DISC_WIDTH, RING_CLEAR = 0.0015, 0.002
RAYS = 360
RANGE_MIN, RANGE_MAX = 0.05, 12.0  # RPLIDAR C1, Gazebo 모델과 같음

ARENA_X, ARENA_Y = 1.98, 0.98  # 벽 안쪽 크기
WALL_T, WALL_H = 0.02, 0.20
# 상자: (가운데 x, y, 크기 x, y, 높이). 라이다 높이(0.125 m)보다 높다
BOXES = ((1.45, 0.75, 0.10, 0.10, 0.20), (0.65, 0.15, 0.10, 0.10, 0.20))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(w, x, y, z) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def rotate(q, v):
    """사원수 q(w, x, y, z)로 벡터 v를 돌린다."""
    w, x, y, z = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx)


def twist_to_wheels(v: float, w: float) -> tuple[float, float]:
    """몸 속도(m/s, rad/s) -> 왼 · 오른 바퀴 각속도(rad/s)."""
    half = w * WHEEL_SEPARATION / 2
    return (v - half) / WHEEL_RADIUS, (v + half) / WHEEL_RADIUS


def wheel_cylinders() -> dict[str, tuple[float, float, float]]:
    """왼 바퀴의 충돌 원통(축 y): 이름 -> (반지름, 길이, 바퀴 링크에서 본 가운데 y). 오른 바퀴는 y 부호만 반대다."""
    half = WHEEL_SEPARATION / 2
    ring = WHEEL_OUTER_Y - half
    return {"disc": (WHEEL_RADIUS, DISC_WIDTH, half - WHEEL_JOINT_Y),
            "ring": (WHEEL_RADIUS - RING_CLEAR, ring, half + ring / 2 - WHEEL_JOINT_Y)}


def limit_rate(now: float, target: float, step: float) -> float:
    return now + max(-step, min(step, target - now))


class WheelOdom:
    """바퀴 각도로 재는 오도메트리. 시작 자리가 (0, 0, 0)이다."""

    def __init__(self, left: float, right: float):
        self.left, self.right = left, right
        self.x = self.y = self.yaw = 0.0

    def update(self, left: float, right: float) -> None:
        # wrap: 물리 엔진이 바퀴 각도를 한 바퀴에서 되감아도 이어진다
        dl, dr = wrap(left - self.left) * WHEEL_RADIUS, wrap(right - self.right) * WHEEL_RADIUS
        self.left, self.right = left, right
        d, turn = (dl + dr) / 2, (dr - dl) / WHEEL_SEPARATION
        self.x += d * math.cos(self.yaw + turn / 2)
        self.y += d * math.sin(self.yaw + turn / 2)
        self.yaw = wrap(self.yaw + turn)


def relative(start, end) -> tuple[float, float, float]:
    """start 자세에서 본 end 자세(앞 +x, 왼쪽 +y, yaw)."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(end[2] - start[2])


def ray_angles() -> list[float]:
    """rplidar_link에서 본 레이 각도. -180도부터 1도씩 360개(양 끝이 겹치지 않게 179도에서 끝남)."""
    return [-math.pi + 2 * math.pi * i / RAYS for i in range(RAYS)]


def lidar_pose(base) -> tuple[float, float, float]:
    """base_footprint 자세 -> 라이다(rplidar_link) 평면 자세."""
    x, y, yaw = base
    return x + LIDAR_IN_BASE[0] * math.cos(yaw), y + LIDAR_IN_BASE[0] * math.sin(yaw), wrap(yaw + math.pi)


def _box_distance(x, y, dx, dy, box) -> float:
    """(x, y)에서 (dx, dy)로 쏜 레이가 상자 옆면에 닿는 거리. 안 닿으면 inf."""
    cx, cy, sx, sy, _ = box
    near, far = 0.0, math.inf
    for p, d, lo, hi in ((x, dx, cx - sx / 2, cx + sx / 2), (y, dy, cy - sy / 2, cy + sy / 2)):
        if abs(d) < 1e-12:
            if not lo <= p <= hi:
                return math.inf
            continue
        a, b = sorted(((lo - p) / d, (hi - p) / d))
        near, far = max(near, a), min(far, b)
    return near if near <= far else math.inf


def expected_hit(x: float, y: float, angle: float) -> tuple[float, str]:
    """임시 경기장 안 (x, y)에서 세계 각도 angle로 쏜 레이의 거리와 닿는 것(east, north, west, south, box0, ...)."""
    dx, dy = math.cos(angle), math.sin(angle)
    hits = []
    if dx:
        hits.append(((ARENA_X - x) / dx, "east") if dx > 0 else (-x / dx, "west"))
    if dy:
        hits.append(((ARENA_Y - y) / dy, "north") if dy > 0 else (-y / dy, "south"))
    hits += [(_box_distance(x, y, dx, dy, b), f"box{i}") for i, b in enumerate(BOXES)]
    return min(hits)


def scan_errors(ranges, base) -> list[tuple[float, str]]:
    """레이마다 (잰 거리 - 계산 거리, 닿아야 할 것). base는 참 base_footprint 자세."""
    x, y, yaw = lidar_pose(base)
    out = []
    for r, a in zip(ranges, ray_angles(), strict=True):
        want, name = expected_hit(x, y, yaw + a)
        out.append((r - want, name))
    return out


def wall_distances(ranges, base) -> dict[str, dict[str, float]]:
    """네 벽을 똑바로 보는 레이의 잰 거리와 계산 거리. 레이 간격이 1도라 가장 가까운 레이를 쓴다."""
    x, y, yaw = lidar_pose(base)
    out = {}
    for name, world in (("east", 0.0), ("north", math.pi / 2), ("west", math.pi), ("south", -math.pi / 2)):
        i = round((wrap(world - yaw) + math.pi) / (2 * math.pi) * RAYS) % RAYS
        want, hit = expected_hit(x, y, yaw + ray_angles()[i])
        out[name] = {"measured": ranges[i], "expected": want, "error": ranges[i] - want, "hit": hit}
    return out


def window_rate(arrivals, begin: float, end: float) -> tuple[float, float]:
    """begin ~ end 사이에 받은 주기(Hz)와 가장 긴 공백(s). 구간 양 끝에서 비어 있던 시간도 공백이다."""
    inside = [t for t in arrivals if begin <= t <= end]
    edges = [begin, *inside, end]
    return len(inside) / (end - begin), max(b - a for a, b in zip(edges, edges[1:], strict=False))


def tf_chain(parents: dict[str, str], child: str, root: str) -> list[str]:
    """child에서 부모를 따라 root까지 간 길(root부터 적음). 끊기면 빈 목록."""
    path = [child]
    while path[-1] != root:
        up = parents.get(path[-1])
        if up is None or up in path:
            return []
        path.append(up)
    return path[::-1]
