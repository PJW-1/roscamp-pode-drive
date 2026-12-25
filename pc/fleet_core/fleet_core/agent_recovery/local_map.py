# ---- 로봇의 local costmap(odom 틀)으로 보는 둘레: 네 방향 여유, 후진과 곧은 이동이 몸을 어디에 대는가 ----
# 이 지도에는 금지 구역 필터가 없어 급행 통로 안의 상자도 보인다(전역 지도에서는 금지 구역 칸에 묻힌다).
# 치명 칸은 lidar가 맞은 자리다. 모두 로봇 몸 틀(회전 중심이 원점, 앞이 +x)로 옮겨, Nav2 발자국 다각형과 잰다.
# lidar는 몸에서 약 3 cm 안의 물체를 실제보다 멀게 읽는다(12-10 실측). 그래서 TOUCH_M 안에 보이는 것은 이미 닿아
# 있을 수 있다고 본다: 그쪽 여유는 0이고, 거기에 더 가까워지는 움직임은 거절한다(멀어지거나 나란한 것만 된다).
# 곧게 가는 길 앞의 것은 TOUCH_M을 남기고 서야 하고, 옆의 것은 지금 옆에 있는 것보다 가까워지면 안 된다.
# 지도(site)를 주면 같은 진열대 · 벽의 칸은 한 물체로 묶어, 칸마다가 아니라 그 물체까지의 가장 가까운 거리끼리 견준다:
# 진열대와 나란히 움직이면 멀리 있던 칸이 다가오지만 진열대에 다가가는 것은 아니다(사용자 지시 12-24). 곧은 면을 1.25 cm 칸으로
# 보면 면이 계단이 되어 2 mm를 견줄 수 없으므로, 묶인 칸은 그 칸들에 맞춘 곧은 선 위로 옮겨 잰다. 같은 면의 칸이 몇 개 빈 곳은
# 메운다: 비워 두면 그 옆에 선 몸에는 진열대가 멀어 보이고, 나란히 조금만 가도 다가간 것이 된다(12-24 녹화)
# 지도가 없거나 오래됐거나, 지나갈 자리가 지도 창(로봇 둘레 약 1 m) 밖이면 "모름"이고 그 움직임은 거절한다
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

from fleet_core.coverage import FOOTPRINT

from .contract import UNKNOWN_NEAR
from .geometry import DIRS

TOUCH_M = 0.03  # 이보다 가깝게 보이면 닿아 있을 수 있다
NEARER_M = 0.002  # 닿아 있을 수 있는 것에 이만큼까지 가까워지는 것은 나란히 가는 것으로 본다
LOOK_M = 1.0  # 여유는 이 거리까지만 잰다
AROUND_M = 0.5  # 여덟 방향의 틈(around)은 이 거리까지만 잰다
TURN_STEP_RAD = math.radians(3)
DRIVE_STEP_M = 0.01
ON_MAP_M = 0.04  # 보이는 칸이 지도의 진열대 · 벽에서 이 안이면 그 진열대 · 벽일 수 있다(위치 오차 + 칸 크기)
FACE_NEAR_M = 0.5  # 면이 지도에서 얼마나 어긋나 보이는지는 로봇에서 이 안의 칸으로 잰다
FACE_CELLS, LINE_CELLS = 4, 10  # 이만큼은 보여야 한 물체로 묶고, 곧은 선을 맞춘다
LINE_SLOPE = 0.1  # 맞춘 선이 지도의 면에서 이보다 기울면(약 6도) 기울기는 쓰지 않는다
MOVED_M = 0.04  # 다른 로봇의 몸에서 이 안에 보이는 칸은 그 로봇의 것으로 본다(위치 오차 + 칸 크기)
TOUCHES = "the body would touch, or get closer to something it may already touch"


def _hull(points) -> np.ndarray:
    """볼록 껍질(반시계 방향)."""
    pts = sorted({(round(float(x), 9), round(float(y), 9)) for x, y in points})

    def half(seq):
        out: list = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(p)
        return out[:-1]
    return np.array(half(pts) + half(reversed(pts)))


BODY = _hull(FOOTPRINT)
BODY_REACH_M = float(np.hypot(BODY[:, 0], BODY[:, 1]).max())  # 회전 중심에서 가장 먼 모서리(뒤쪽)
OUTLINE_STEP_M = 0.01
OUTLINE = np.vstack([a + (b - a) * np.arange(0.0, 1.0, OUTLINE_STEP_M / max(OUTLINE_STEP_M, float(np.hypot(*(b - a)))))[:, None]
                     for a, b in zip(BODY, np.roll(BODY, -1, axis=0), strict=True)])  # 몸 겉면의 점들(다른 로봇의 몸을 놓을 때)
TURN_RING = BODY_REACH_M * np.array([(math.cos(k * math.tau / 32), math.sin(k * math.tau / 32)) for k in range(32)])


def _turned(shape: np.ndarray, angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return shape @ np.array(((c, s), (-s, c)))


def _signed_gap(points: np.ndarray, shape: np.ndarray) -> np.ndarray:
    """점마다 볼록 다각형까지의 거리(안이면 음수)."""
    a, e = shape, np.roll(shape, -1, axis=0) - shape
    size = np.hypot(e[:, 0], e[:, 1])
    d = points[:, None, :] - a[None, :, :]
    side = (d[:, :, 0] * e[:, 1] - d[:, :, 1] * e[:, 0]) / size  # 반시계 다각형의 바깥쪽이 +
    t = np.clip((d * e).sum(axis=2) / size ** 2, 0.0, 1.0)
    out = np.hypot(d[:, :, 0] - t * e[:, 0], d[:, :, 1] - t * e[:, 1]).min(axis=1)
    deep = side.max(axis=1)
    return np.where(deep <= 0.0, deep, out)


@dataclass(frozen=True)
class LocalMap:
    """로봇 하나의 local costmap 치명 칸과, 받을 때의 map -> odom(map에서 본 odom 자세)."""
    lmap: object  # LethalMap, odom 틀. at은 받은 시각에서 그때 이미 지난 나이를 뺀 것
    tf: tuple  # (x, y, yaw)

    def saved(self) -> dict:
        """판단 기록에 남기는 모습. 이것과 보낸 자세로 관제 검사를 나중에 그대로 다시 할 수 있다."""
        m = self.lmap
        return {"res": m.res, "ox": round(m.ox, 4), "oy": round(m.oy, 4), "width": m.width, "height": m.height,
                "at": round(m.at, 3), "cells": sorted(m.cells), "tf": [round(v, 5) for v in self.tf]}


class NearView:
    """판단 하나 동안 쓰는 로봇 둘레. pose는 관제가 아는 로봇 자세(map 틀). site(지도)를 주면 진열대 · 벽을 한 물체로 본다."""

    def __init__(self, local: LocalMap, pose, site=None, found=None):
        self.local, self.pose = local, tuple(pose)
        lmap, (tx, ty, th) = local.lmap, local.tf
        c, s = math.cos(th), math.sin(th)
        dx, dy = pose[0] - tx, pose[1] - ty
        self._at = (dx * c + dy * s, -dx * s + dy * c)  # odom 틀의 로봇 자리
        self._yaw = pose[2] - th
        self._box = (lmap.ox, lmap.oy, lmap.ox + lmap.width * lmap.res, lmap.oy + lmap.height * lmap.res)
        cells = np.fromiter(lmap.cells, dtype=np.int64, count=len(lmap.cells))
        centres = np.column_stack((lmap.ox + (cells % lmap.width + 0.5) * lmap.res,
                                   lmap.oy + (cells // lmap.width + 0.5) * lmap.res))
        self._cells = _turned(centres - self._at, -self._yaw)
        self._cell_m = lmap.res * math.sqrt(0.5)  # 칸 중심에서 모서리까지. 칸 모서리도 빠뜨리지 않게 늘 뺀다
        if found is None:
            found = np.full(len(cells), -1), centres, np.full(0, -1), np.zeros((0, 2))
            if site is not None and len(cells):
                thing, at, *filled = _things(_turned(centres, th) + (tx, ty), site, pose[:2], lmap.res)
                found = thing, _turned(at - (tx, ty), -th), filled[0], _turned(filled[1] - (tx, ty), -th)
        self._found = found
        # 칸(메운 자리까지)마다 어느 진열대 · 벽의 것인가. -1은 지도에 없는 것(칸마다 따로 본다)
        self._thing = np.concatenate((found[0], found[2]))
        # 움직임 검사에 쓰는 칸 자리(묶인 칸은 맞춘 선 위)
        self._solid = _turned(np.vstack((found[1], found[3])) - self._at, -self._yaw)

    @property
    def cells(self) -> np.ndarray:
        """지도 창 전체의 치명 칸 중심(몸 틀)."""
        return self._cells

    @property
    def cell_m(self) -> float:
        """칸 중심에서 칸 모서리까지."""
        return self._cell_m

    # ---- 같은 지도를 다른 자세에서(물러난 뒤 돌 수 있는지 미리 본다) ----
    def at(self, pose) -> NearView:
        return NearView(self.local, pose, found=self._found)

    # ---- 다른 로봇이 was에서 now로 옮겨 선 것으로 본 둘레(지도 자세). 두 로봇이 함께 움직이는 답을 미리 검사할 때(pair.py) ----
    def with_robot_moved(self, was, now) -> NearView:
        """was의 몸에서 MOVED_M 안의 칸은 그 로봇의 것으로 보아 비운다(지도의 진열대 · 벽으로 묶인 칸은 그대로 둔다). 그 로봇에 붙어 있던 다른
        물체도 함께 지워지므로, 이것으로 받은 움직임은 떠나기 직전에 진짜 지도로 다시 검사한다. now에는 몸의 겉면을 채운다."""
        lmap, (tx, ty, th) = self.local.lmap, self.local.tf
        cells = np.fromiter(lmap.cells, dtype=np.int64, count=len(lmap.cells))
        here = _turned(self._cells, self.pose[2]) + self.pose[:2]
        keep = (self._found[0] >= 0) | (_signed_gap(_turned(here - was[:2], -was[2]), BODY) > MOVED_M)
        body = _turned(_turned(OUTLINE, now[2]) + (now[0] - tx, now[1] - ty), -th)
        col, row = (np.floor((body[:, k] - low) / lmap.res).astype(np.int64) for k, low in enumerate((lmap.ox, lmap.oy)))
        inside = (col >= 0) & (col < lmap.width) & (row >= 0) & (row < lmap.height)
        more = np.setdiff1d(row[inside] * lmap.width + col[inside], cells[keep])
        centres = np.column_stack((lmap.ox + (more % lmap.width + 0.5) * lmap.res, lmap.oy + (more // lmap.width + 0.5) * lmap.res))
        numbers = np.concatenate((cells[keep], more))
        moved = replace(lmap, cells=frozenset(numbers.tolist()))
        # NearView는 칸을 집합의 차례로 읽는다: 물체 번호와 자리도 그 차례로 맞춘다
        order = np.argsort(numbers)
        order = order[np.searchsorted(numbers[order], np.fromiter(moved.cells, dtype=np.int64, count=len(moved.cells)))]
        thing = np.concatenate((self._found[0][keep], np.full(len(more), -1)))[order]
        spot = np.vstack((self._found[1][keep], centres))[order]
        return NearView(LocalMap(moved, self.local.tf), self.pose, found=(thing, spot, *self._found[2:]))

    # ---- 휘거나 도는 움직임: 지금 몸 기준 자세 (앞, 왼쪽, 돈 각)을 차례로 지날 때. 되면 빈 글 ----
    def sweep(self, poses, keep_m: float = TOUCH_M, far_only: bool = False, was: dict | None = None) -> str:
        """둘레와 keep_m을 남겨야 한다. 이미 그보다 가까이 선 것(진열대 · 벽은 통째로)에는 더 다가가지만 않으면 된다.
        far_only면 그 가까이 선 것은 보지 않는다. was(beside)를 주면 거기 든 진열대 · 벽은 그때의 거리와 견준다: 가는 동안 잠깐
        멀어졌다고 처음에 받아 준 길을 세우지 않게 한다."""
        p = np.asarray(poses, dtype=float)
        c, s = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]
        x, y = p[:, 0][:, None], p[:, 1][:, None]
        corners = np.stack((x + BODY[:, 0] * c - BODY[:, 1] * s, y + BODY[:, 0] * s + BODY[:, 1] * c), axis=2)
        if not self._covers(corners.reshape(-1, 2)):
            return UNKNOWN_NEAR
        look = BODY_REACH_M + TOUCH_M + self._cell_m
        low, high = p[:, :2].min(axis=0) - look, p[:, :2].max(axis=0) + look
        near = ((self._solid > np.minimum(low, -look)) & (self._solid < np.maximum(high, look))).all(axis=1)
        cells = self._solid[near]
        if not len(cells):
            return ""
        now, things = _per_thing(_signed_gap(cells, BODY), self._thing[near]), self._thing[near]
        for k, gap in (was or {}).items():
            now[things == k] = np.minimum(now[things == k], gap)
        floor = np.minimum(now - NEARER_M, keep_m + self._cell_m)
        dx, dy = cells[:, 0] - x, cells[:, 1] - y
        seen = np.stack((dx * c + dy * s, -dx * s + dy * c), axis=2)  # 자세마다 그 몸에서 본 칸
        gaps = _signed_gap(seen.reshape(-1, 2), BODY).reshape(len(p), -1)
        if far_only:
            gaps = gaps[:, floor >= keep_m + self._cell_m]
            floor = keep_m + self._cell_m
        return TOUCHES if (gaps < floor).any() else ""

    # ---- 지금 진열대 · 벽마다 몸까지의 거리 ----
    def beside(self) -> dict:
        gaps = _signed_gap(self._solid, BODY) if len(self._solid) else np.zeros(0)
        return {int(k): float(gaps[self._thing == k].min()) for k in np.unique(self._thing[self._thing >= 0])}

    # ---- 지도 창 안인가 ----
    def _covers(self, points: np.ndarray) -> bool:
        p = _turned(points, self._yaw) + self._at
        x0, y0, x1, y1 = self._box
        return bool((p[:, 0] >= x0 + TOUCH_M).all() and (p[:, 0] <= x1 - TOUCH_M).all()
                    and (p[:, 1] >= y0 + TOUCH_M).all() and (p[:, 1] <= y1 - TOUCH_M).all())

    # ---- 보던 방향 그대로 곧게 뒤로. 되면 빈 글, 안 되면 까닭(go도 같다) ----
    def back(self, distance_m: float) -> str:
        return self._drive(BODY, math.pi, distance_m)

    # ---- 제자리에서 점 쪽으로 돈 뒤 곧게 앞으로. (x, y)는 map 틀 ----
    def go(self, x: float, y: float) -> str:
        dx, dy = x - self.pose[0], y - self.pose[1]
        turn = math.remainder(math.atan2(dy, dx) - self.pose[2], math.tau)
        return self._turn(turn) or self._drive(_turned(BODY, turn), turn, math.hypot(dx, dy))

    def _turn(self, turn: float) -> str:
        n = max(1, math.ceil(abs(turn) / TURN_STEP_RAD))
        return self.sweep([(0.0, 0.0, turn * k / n) for k in range(1, n + 1)])

    def _drive(self, shape: np.ndarray, angle: float, distance_m: float) -> str:
        """shape(몸)가 angle 쪽으로 distance_m만큼 곧게 옮겨 간다."""
        step = distance_m * np.array((math.cos(angle), math.sin(angle)))
        if not self._covers(np.vstack((shape, shape + step))):
            return UNKNOWN_NEAR
        known = self._thing >= 0
        if known.any() and self._nears_a_thing(shape, step, distance_m):
            return TOUCHES
        cells, body = _turned(self._solid[~known], -angle), _turned(shape, -angle)  # 가는 쪽이 +x
        if self._room_ahead(cells, body, self._cell_m) < distance_m + TOUCH_M:
            return TOUCHES
        (rear, low), (front, high) = body.min(axis=0), body.max(axis=0)
        x = cells[:, 0]
        for gap in (cells[:, 1] - high - self._cell_m, low - cells[:, 1] - self._cell_m):  # 왼쪽 · 오른쪽 옆
            beside = (gap >= 0.0) & (gap < TOUCH_M) & (x > rear - TOUCH_M)
            now = gap[beside & (x < front + TOUCH_M)].min(initial=TOUCH_M)
            if (gap[beside & (x < front + distance_m + TOUCH_M)] < now - NEARER_M).any():
                return TOUCHES
        return ""

    def _nears_a_thing(self, shape: np.ndarray, step: np.ndarray, distance_m: float) -> bool:
        """step만큼 곧게 가는 동안 진열대 · 벽과 TOUCH_M을 못 남기는가(이미 더 가까운 것에는 더 다가가는가)."""
        look = BODY_REACH_M + TOUCH_M + self._cell_m
        near = (self._thing >= 0) & ((self._solid > np.minimum(step, 0.0) - look)
                                     & (self._solid < np.maximum(step, 0.0) + look)).all(axis=1)
        if not near.any():
            return False
        cells, n = self._solid[near], max(1, math.ceil(distance_m / DRIVE_STEP_M))
        floor = np.minimum(_per_thing(_signed_gap(cells, shape), self._thing[near]) - NEARER_M, TOUCH_M + self._cell_m)
        return any((_signed_gap(cells - step * k / n, shape) < floor).any() for k in range(1, n + 1))

    def _room_ahead(self, cells: np.ndarray, body: np.ndarray, pad) -> float:
        """+x로 갈 때 몸이 지나는 폭 안의 가장 가까운 칸까지(LOOK_M까지만 잰다). pad는 칸의 크기(칸마다 달라도 된다)."""
        low, high = body[:, 1].min(), body[:, 1].max()
        on_way = (cells[:, 0] >= 0.0) & (cells[:, 1] > low - pad) & (cells[:, 1] < high + pad)
        if not on_way.any():
            return LOOK_M
        cells, pad = cells[on_way], np.broadcast_to(pad, len(cells))[on_way]
        edge = np.max([_front_edge(body, np.clip(cells[:, 1] + k * pad, low, high)) for k in (-1.0, 0.0, 1.0)], axis=0)
        return min(LOOK_M, float((cells[:, 0] - pad - edge).min()))

    # ---- 제자리에서 한 바퀴 돌 때 가장 먼 모서리와 둘레 사이에 남는 거리(음수면 닿는다). 도는 원이 지도 창 밖이면 None(모름) ----
    def turn_room(self) -> float | None:
        if not self._covers(TURN_RING):
            return None
        if not len(self._cells):
            return LOOK_M
        return min(LOOK_M, float(np.hypot(self._cells[:, 0], self._cells[:, 1]).min()) - self._cell_m - BODY_REACH_M)

    # ---- 네 방향으로 몸이 곧게 옮겨 갈 수 있는 거리. 3 cm 안에 보이면 0. robots는 다른 로봇들의 지도 자세 ----
    def clearance(self, robots=()) -> dict:
        """다른 로봇은 관제가 아는 자세에 몸을 놓아 본다: 0.4 m 뒤의 낮은 로봇은 지도에 몇 칸만 찍혀 빈 것으로 보였다(12-24 두 대 장면)."""
        bodies = self._bodies(robots)
        return {name: self._room(turn, bodies) for name, turn in
                (("front", 0.0), ("left", math.pi / 2), ("back", math.pi), ("right", -math.pi / 2))}

    def _bodies(self, robots) -> np.ndarray:
        """다른 로봇들의 몸 겉면 점(내 몸 틀)."""
        spots = [_turned(_turned(OUTLINE, yaw) + (x - self.pose[0], y - self.pose[1]), -self.pose[2]) for x, y, yaw in robots]
        return np.vstack(spots) if spots else np.zeros((0, 2))

    # ---- 몸 둘레 여덟 방향마다 몸에서 가장 가까운 것까지의 틈. 방향은 회전 중심에서 본다(45도씩) ----
    def around(self, robots=()) -> dict:
        """앞 · 뒤 · 옆으로 곧게 가는 거리(clearance)로는 안 보이는 비스듬한 물체를 알려 준다. 3 cm 안이면 0, 지도 창 밖이면 None."""
        if not self._covers(TURN_RING * (1.0 + AROUND_M / BODY_REACH_M)):
            return dict.fromkeys(DIRS)
        out = np.full(len(DIRS), AROUND_M)
        for points, pad in ((self._cells, self._cell_m), (self._bodies(robots), OUTLINE_STEP_M / 2)):
            if len(points):
                sector = np.round(np.arctan2(points[:, 1], points[:, 0]) / (math.pi / 4)).astype(int) % len(DIRS)
                np.minimum.at(out, sector, _signed_gap(points, BODY) - pad)
        return {name: 0.0 if gap <= TOUCH_M else math.floor(gap * 1000) / 1000
                for name, gap in zip(DIRS, out.tolist(), strict=True)}

    def _room(self, angle: float, bodies: np.ndarray) -> float:
        pad = np.full(len(self._solid), self._cell_m)
        if (known := self._thing >= 0).any():  # 나란히 지나가는 진열대 · 벽은 길을 막지 않는다
            now = _per_thing(_signed_gap(self._solid, BODY), self._thing)
            pad[known] = np.clip(now[known] - NEARER_M, 0.0, self._cell_m)
        room = min(self._room_ahead(_turned(self._solid, -angle), _turned(BODY, -angle), pad),
                   self._room_ahead(_turned(bodies, -angle), _turned(BODY, -angle), OUTLINE_STEP_M / 2))
        step = np.array((math.cos(angle), math.sin(angle)))
        while room > 0.0 and not self._covers(BODY + step * room):  # 지도 창 밖은 모르니 창 끝까지만
            room -= 0.02
        return 0.0 if room <= TOUCH_M else math.floor(room * 1000) / 1000


class SteadyView:
    """로봇이 서 있는 동안 잇달아 받은 지도 몇 장으로 본 둘레(첫째가 가장 새 것). 움직임은 모든 장에서 되어야 되는 것이고, 거리는 장마다
    잰 것 가운데 가장 짧다. 서 있는 로봇에게도 지도는 한 칸씩 달리 와서, 한 장에서만 되는 움직임은 다음 장에서 거절된다(12-24 두 대 장면).
    칸을 그대로 쓰는 것(rl_escape)은 장마다 따로 본다(escape.check)."""

    def __init__(self, views):
        self.views = tuple(views)
        first = self.views[0]
        self.local, self.pose, self.cells, self.cell_m = first.local, first.pose, first.cells, first.cell_m

    def at(self, pose) -> SteadyView:
        return SteadyView([v.at(pose) for v in self.views])

    def with_robot_moved(self, was, now) -> SteadyView:
        return SteadyView([v.with_robot_moved(was, now) for v in self.views])

    def _trouble(self, look) -> str:
        return next((why for v in self.views if (why := look(v))), "")

    def sweep(self, poses, *args, **kw) -> str:
        return self._trouble(lambda v: v.sweep(poses, *args, **kw))

    def back(self, distance_m: float) -> str:
        return self._trouble(lambda v: v.back(distance_m))

    def go(self, x: float, y: float) -> str:
        return self._trouble(lambda v: v.go(x, y))

    def turn_room(self) -> float | None:
        return _least([v.turn_room() for v in self.views])

    def clearance(self, robots=()) -> dict:
        return self._shortest([v.clearance(robots) for v in self.views])

    def around(self, robots=()) -> dict:
        return self._shortest([v.around(robots) for v in self.views])

    @staticmethod
    def _shortest(seen: list) -> dict:
        return {name: _least([one[name] for one in seen]) for name in seen[0]}


def _least(values: list) -> float | None:
    """가장 작은 값. 하나라도 모르면(None) 모름."""
    return None if any(v is None for v in values) else min(values)


# ---- 보이는 칸을 지도의 진열대 · 벽으로 묶기 ----
def _things(cells: np.ndarray, site, robot, res: float) -> tuple:
    """칸(map 틀)마다 어느 진열대 · 벽의 것인가(-1은 지도에 없는 것)와, 묶인 칸을 곧은 선 위로 옮긴 자리, 그 선에서 칸이 빈 곳을 메운
    점들(물체, 자리). 믿는 자리가 조금 틀려 면이 통째로 어긋나 보이는 만큼은 맞춰 주고, 그 면에서 한 칸 넘게 튀어나온 것은 진열대에
    붙은 상자 같은 다른 물체로 본다."""
    thing, at, best = np.full(len(cells), -1), cells.copy(), np.full(len(cells), np.inf)
    filled = [(np.full(0, -1), np.zeros((0, 2)))]
    beside = np.hypot(*(cells - robot).T) < FACE_NEAR_M
    x0, y0, x1, y1 = site.bounds()
    # 면 하나 = (바깥쪽 축, 부호, 자리, 면의 두 끝). 벽은 면 하나가 한 물체이고, 진열대는 네 면이 한 물체다
    walls = [[(0, 1, x0, y0, y1)], [(0, -1, x1, y0, y1)], [(1, 1, y0, x0, x1)], [(1, -1, y1, x0, x1)]]
    shelves = [[(0, -1, a, b, d), (0, 1, c, b, d), (1, -1, b, a, c), (1, 1, d, a, c)] for a, b, c, d in site.shelves]
    for k, faces in enumerate([*walls, *shelves]):
        outs = np.array([sign * (cells[:, axis] - edge) for axis, sign, edge, *_ in faces])
        side, deep = outs.argmax(axis=0), outs.max(axis=0)
        off = np.where((outs > 0.0).sum(axis=0) > 1, np.hypot(*np.sort(outs, axis=0)[-2:]), deep) if len(faces) > 1 else deep
        may = (np.abs(off) <= ON_MAP_M) & (np.abs(off) < best)
        if (may & beside).sum() < FACE_CELLS:
            continue
        mine = may & (off <= np.median(off[may & beside]) + res)
        corner = np.zeros(len(cells), bool)
        for i, (axis, sign, edge, low, high) in enumerate(faces):
            seen = may & (side == i)
            shown = sign * (robot[axis] - edge) > 0.0  # 로봇이 이 면의 바깥쪽에 있다(로봇에게 보이는 면)
            line = _line(cells[seen & beside, 1 - axis], outs[i][seen & beside], res)
            if line is None:  # 몇 칸 안 보이는 면(진열대의 짧은 옆면): 그 면의 어긋남을 모르니 지도의 자리에서 한 칸까지 그 면으로 본다
                mine[seen] |= outs[i][seen] <= res
                continue
            fitted = line[0] + line[1] * cells[:, 1 - axis]
            mine[seen] = outs[i][seen] <= fitted[seen] + res
            # 보이는 면의 끝에서 두 칸 안에 같은 선 위로 이어진 칸은 이 면의 모서리다. 옆면의 것으로 치면 옆면은 몇 칸 안 보여 어긋남을 맞추지
            # 못하고, 진열대와 나란히 끝을 지나가는 것까지 거절한다(12-24 점검 H1 F-2). 안 보이는 뒷면은 뺀다: 진열대 두께가 4 cm라
            # 믿는 자리가 1.6 cm만 틀려도 앞면의 칸 일부가 뒷면에 더 가깝고, 그 선으로 앞면의 칸을 옮기면 진열대가 멀어 보인다
            along = cells[:, 1 - axis]
            end = shown & may & ~seen & (np.abs(outs[i] - fitted) <= res) & (along > low - 2 * res) & (along < high + 2 * res)
            corner |= end
            # 앞에서 보이는 면의 것으로 정한 칸(corner)을 뒷면이 되가져가지 않는다: 몸 옆 구간에 뒷줄만 찍히면 거기만 패인 것처럼 보여
            # 나란히 물러나는 것까지 다가가는 것이 된다(12-24 두 대 장면 점검 H2)
            flat = (seen & mine & ~corner & (outs[i] >= fitted - res)) | end
            at[flat, axis] = edge + sign * fitted[flat]
            spot = _holes(along[flat], res)
            more = np.empty((len(spot), 2))
            more[:, 1 - axis], more[:, axis] = spot, edge + sign * (line[0] + line[1] * spot)
            filled.append((np.full(len(spot), k), more))
        mine |= corner
        thing[mine], best[mine] = k, np.abs(off[mine])
    return thing, at, np.concatenate([k for k, _ in filled]), np.vstack([p for _, p in filled])


def _holes(along: np.ndarray, res: float) -> np.ndarray:
    """면을 따라 놓인 칸들 사이에서 칸이 빈 자리. 진열대 · 벽은 지도에 있는 이어진 물체다."""
    s = np.unique(along)
    out = [np.arange(a + res, b - res / 2, res) for a, b in zip(s[:-1], s[1:], strict=True) if b - a > 1.5 * res]
    return np.concatenate(out) if out else np.zeros(0)


def _line(along: np.ndarray, out: np.ndarray, res: float) -> tuple | None:
    """면을 따라간 자리 along에서 면이 바깥으로 나온 거리 = a + b * along. 붙은 상자의 칸은 빼고 다시 맞춘다. 칸이 적으면 None."""
    if len(along) < LINE_CELLS:
        return None
    fit = (float(np.median(out)), 0.0)
    for _ in range(2):
        near = np.abs(out - fit[0] - fit[1] * along) <= res
        if near.sum() < LINE_CELLS or np.ptp(along[near]) < LINE_CELLS * res:
            break
        slope, base = np.polyfit(along[near], out[near], 1)
        fit = (float(base), float(slope)) if abs(slope) <= LINE_SLOPE else (float(np.median(out[near])), 0.0)
    return fit


def _per_thing(gaps: np.ndarray, things: np.ndarray) -> np.ndarray:
    """칸마다의 거리에서, 묶인 칸은 그 물체까지의 가장 가까운 거리로 바꾼 것."""
    out = gaps.copy()
    for k in np.unique(things[things >= 0]):
        out[things == k] = gaps[things == k].min()
    return out


def _front_edge(body: np.ndarray, y: np.ndarray) -> np.ndarray:
    """몸 다각형에서 옆 자리 y마다 가장 앞(+x)."""
    best = np.full(len(y), -np.inf)
    for a, b in zip(body, np.roll(body, -1, axis=0), strict=True):
        lo, hi = min(a[1], b[1]), max(a[1], b[1])
        if hi - lo < 1e-12:
            x = np.full(len(y), max(a[0], b[0]))
        else:
            x = a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
        best = np.where((y >= lo - 1e-9) & (y <= hi + 1e-9), np.maximum(best, x), best)
    return best
