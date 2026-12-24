# ---- 달리는 중 위치 잃음 확인(loc_watch, ROS 없음): 지금 자세가 맞다면 못 지나갈 벽을 뚫은 라이다 빔의 비율로 본다 ----
# 다른 로봇 · 사람 · 상자는 빔을 짧게만 하므로 이 비율을 올리지 않는다. 시작 자리 확인(loc_trust)의 점수(맞은 빔의 비율)는
# 앞이 가리면 내려가서, 달리는 중에는 자리가 맞는 때와 틀린 때를 가르지 못했다.
# 값은 녹화로 정했다(results/2026-12-24/person_order/pose_watch/replay.py): 자리가 맞으면 0.17 이상이 3 s 이어진 적이 없다.
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# RobotState.detail에 싣는 글. 관제(fleet_core.common.commands)와 같은 글
POSE_SUSPECT = "POSE_SUSPECT"
POSE_RECOVERED = "POSE_RECOVERED"


@dataclass(frozen=True)
class WatchParams:
    lost_ratio: float = 0.17  # 뚫은 빔이 이 비율 이상이면 자리가 의심스럽다
    found_ratio: float = 0.15  # 이 비율 아래이고
    found_fit: float = 0.60  # 지도 벽과 맞은 빔이 이 비율 이상이면 다시 맞는다
    hold_s: float = 3.0  # 의심도 회복도 이만큼 이어져야 바꾼다
    pause_s: float = 2.5  # 보는 사이가 이보다 벌어지면 처음부터 다시 센다
    over_m: float = 0.08  # 지도 벽보다 이만큼 넘게 멀리 재면 뚫은 것, 이 안이면 맞은 것
    near_m: float = 0.10  # 지도 벽이 이 거리 안(라이다 눈앞)이거나
    far_m: float = 1.5  # 이보다 먼 빔은 쓰지 않는다(먼 빔은 방향이 조금만 틀려도 크게 어긋난다)
    min_beams: int = 30  # 쓸 빔이 이보다 적으면 답하지 않는다
    beams: int = 160  # 한 바퀴에서 고르게 쓰는 빔 수


class WallGrid:
    """WallMap(벽까지의 거리)을 numpy 배열로 든 것."""

    def __init__(self, walls):
        self.dist = np.asarray(walls._dist, dtype=float).reshape(walls.height, walls.width)
        self.resolution = walls.resolution
        self.origin_x, self.origin_y = walls.origin_x, walls.origin_y

    def at(self, x, y):
        """점마다 벽까지의 거리. 지도 밖은 벽."""
        h, w = self.dist.shape
        i = np.floor((x - self.origin_x) / self.resolution).astype(int)
        j = np.floor((y - self.origin_y) / self.resolution).astype(int)
        inside = (i >= 0) & (i < w) & (j >= 0) & (j < h)
        return np.where(inside, self.dist[np.clip(j, 0, h - 1), np.clip(i, 0, w - 1)], 0.0)

    def cast(self, x: float, y: float, angles, max_r: float):
        """(x, y)에서 쏜 광선마다 벽 칸에 닿는 거리. max_r 안에 없으면 inf."""
        c, s, res = np.cos(angles), np.sin(angles), self.resolution
        r, hit = np.zeros(len(angles)), np.full(len(angles), np.inf)
        live = np.ones(len(angles), dtype=bool)
        while live.any():
            d = self.at(x + r * c, y + r * s)
            touch = live & (d < res)
            hit[touch] = r[touch]
            live &= ~touch
            r = np.where(live, r + np.maximum(0.9 * d - res, res / 2), r)  # 거리 변환이 조금 크게 재므로 덜 간다
            live &= r < max_r
        return hit


def compare(grid: WallGrid, laser, ranges, angle_min: float, angle_inc: float, range_min: float,
            range_max: float, p: WatchParams) -> tuple[float, float] | None:
    """라이다가 laser(map x, y, 방향)에 있다면 지도 벽을 (뚫은 빔의 비율, 맞은 빔의 비율). 라이다 자리가 벽 안이면 (1, 0).
    쓸 빔이 모자라면 None."""
    if float(grid.at(np.array([laser[0]]), np.array([laser[1]]))[0]) < grid.resolution:
        return 1.0, 0.0
    pick = np.arange(0, len(ranges), max(1, len(ranges) // p.beams))
    r = np.asarray(ranges, dtype=float)[pick]
    wall = grid.cast(laser[0], laser[1], laser[2] + angle_min + pick * angle_inc, p.far_m)
    use = np.isfinite(r) & (r >= range_min) & (r <= range_max) & (wall >= p.near_m) & (wall <= p.far_m)
    if int(use.sum()) < p.min_beams:
        return None
    over = r[use] - wall[use]
    return float((over > p.over_m).mean()), float((np.abs(over) <= p.over_m).mean())


class LocWatch:
    """잰 것(compare의 답)을 차례로 받아 위치를 잃었는지(lost) 정한다."""

    def __init__(self, params: WatchParams):
        self.p = params
        self.lost, self.note = False, ""
        self._since: float | None = None  # 바꿀 까닭이 이어지기 시작한 때
        self._seen: float | None = None  # 마지막으로 답이 있던 때

    def step(self, now: float, seen: tuple[float, float] | None, pose) -> bool:
        """한 번 본 결과를 넣는다. lost가 바뀌면 참."""
        through, fit = seen or (0.0, 0.0)
        turning = seen is not None and (through < self.p.found_ratio and fit >= self.p.found_fit if self.lost
                                        else through >= self.p.lost_ratio)
        if self._seen is None or now - self._seen > self.p.pause_s or not turning:
            self._since = None
        self._seen = now if seen is not None else None
        if not turning:
            return False
        if self._since is None:
            self._since = now
        if now - self._since < self.p.hold_s - 1e-6:
            return False
        self.lost, self._since = not self.lost, None
        self.note = (f"{POSE_SUSPECT if self.lost else POSE_RECOVERED} through={through:.2f} fit={fit:.2f} at "
                     f"({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg)")
        return True
