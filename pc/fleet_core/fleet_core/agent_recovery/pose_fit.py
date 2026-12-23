# ---- 관제가 아는 자세가 맞나: 로봇의 local costmap을 지도의 벽 · 진열대에 대 보고, 틀리면 다시 찾는다 ----
# 맞는 정도(fit): 아는 자세에 지도 창 전체의 치명 칸을 놓고, 칸마다 가장 가까운 벽 · 진열대 겉면까지의 거리 d로
# exp(-(d / 3 cm)^2)을 평균한다. 1이면 모두 벽 위다. 상자 · 사람 · 다른 로봇의 칸은 값을 낮춘다.
# 다시 찾기(search): 둘레 0.7 m 칸으로 아는 자리 ±36 cm와 모든 방향을 훑어 가장 잘 맞는 자세와, 그것이 떨어진 다른
# 자세보다 얼마나 잘 맞는지(확실함)를 준다. 맞는 정도가 높을 때 찾은 자세는 쓰면 안 된다(136도까지 틀렸다).
# 문턱과 검증(시뮬레이션 녹화 86번)은 results/2026-12-23/agent_pose_check/README.md. 계산을 바꾸면 그 문턱도 다시 재야 한다
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np

from .local_map import _turned

SURE_GAP = 0.13  # 확실함이 이 값 이상일 때만 찾은 자세로 고친다
MIN_CELLS = 20  # 치명 칸이 이보다 적으면 모름
WALL_STEP_M = 0.01
GRID_M = 0.01
PAD_M = 0.6  # 경기장 밖으로 이만큼까지 거리를 미리 재 둔다
FIT_SIGMA_M, FINE_SIGMA_M = 0.03, 0.02
SEARCH_CELLS_M = 0.7
SEARCH_REACH_M, SEARCH_STEP_M, SEARCH_TURN_DEG = 0.36, 0.03, 4
OTHER_M, OTHER_RAD = 0.10, math.radians(20)  # 이만큼 떨어져야 "다른 자세"다


def _outline(rect) -> np.ndarray:
    x0, y0, x1, y1 = rect
    x = np.linspace(x0, x1, max(2, int((x1 - x0) / WALL_STEP_M) + 1))
    y = np.linspace(y0, y1, max(2, int((y1 - y0) / WALL_STEP_M) + 1))
    return np.vstack([np.column_stack((x, np.full(len(x), y0))), np.column_stack((x, np.full(len(x), y1))),
                      np.column_stack((np.full(len(y), x0), y)), np.column_stack((np.full(len(y), x1), y))])


class Walls:
    """격자점마다 가장 가까운 벽 · 진열대 겉면까지의 거리."""

    def __init__(self, bounds, shelves):
        points = np.vstack([_outline(bounds), *(_outline(s) for s in shelves)])
        self._x = np.arange(bounds[0] - PAD_M, bounds[2] + PAD_M, GRID_M)
        self._y = np.arange(bounds[1] - PAD_M, bounds[3] + PAD_M, GRID_M)
        across = (self._x[:, None] - points[None, :, 0]) ** 2
        self._far = np.array([np.sqrt((across + (y - points[None, :, 1]) ** 2).min(axis=1)) for y in self._y],
                             dtype=np.float32)

    def score(self, points: np.ndarray, sigma_m: float) -> np.ndarray:
        """점 묶음(..., n, 2)마다 맞는 정도."""
        j = np.clip(((points[..., 0] - self._x[0]) / GRID_M + 0.5).astype(int), 0, len(self._x) - 1)
        i = np.clip(((points[..., 1] - self._y[0]) / GRID_M + 0.5).astype(int), 0, len(self._y) - 1)
        return np.exp(-(self._far[i, j] / sigma_m) ** 2).mean(axis=-1)


@lru_cache(maxsize=4)
def _walls(bounds, shelves) -> Walls:
    return Walls(bounds, shelves)


def walls_of(site) -> Walls:
    """경기장마다 한 번 만든다(0.3 s쯤)."""
    return _walls(tuple(site.bounds()), tuple(tuple(s) for s in site.shelves))


def fit(near, walls: Walls) -> float | None:
    """near(NearView)의 자세가 지도와 맞는 정도. 보이는 것이 거의 없으면 None = 모름."""
    if len(near.cells) < MIN_CELLS:
        return None
    return float(walls.score(_turned(near.cells, near.pose[2]) + near.pose[:2], FIT_SIGMA_M))


def search(near, walls: Walls) -> tuple[tuple, float]:
    """(가장 잘 맞는 자세 (x, y, yaw), 확실함). 0.2 ~ 0.7 s 걸린다: 관제의 틱 안에서 부르지 않는다."""
    cells = near.cells[np.hypot(near.cells[:, 0], near.cells[:, 1]) < SEARCH_CELLS_M]
    if len(cells) < MIN_CELLS:
        return near.pose, 0.0
    x, y = near.pose[:2]
    offs = np.arange(-SEARCH_REACH_M, SEARCH_REACH_M + 0.001, SEARCH_STEP_M)
    dx, dy = (g.ravel() for g in np.meshgrid(offs, offs, indexing="ij"))
    spots = np.column_stack((x + dx, y + dy))
    yaws = np.radians(np.arange(0, 360, SEARCH_TURN_DEG))
    found = np.array([walls.score(_turned(cells, a)[None] + spots[:, None], FIT_SIGMA_M) for a in yaws])
    k, s = np.unravel_index(int(found.argmax()), found.shape)
    top = (*spots[s], yaws[k])
    turn = np.abs(np.remainder(yaws - top[2] + math.pi, math.tau) - math.pi)
    apart = (np.hypot(spots[:, 0] - top[0], spots[:, 1] - top[1])[None] > OTHER_M) | (turn[:, None] > OTHER_RAD)
    gap = float(found[k, s] - found[apart].max(initial=0.0))
    best = top
    for step in (0.01, 0.005):
        best = _finer(cells, walls, best, step)
    return (float(best[0]), float(best[1]), math.remainder(float(best[2]), math.tau)), gap


def _finer(cells, walls: Walls, at, step: float) -> tuple:
    offs = np.arange(-3, 4) * step
    dx, dy = (g.ravel() for g in np.meshgrid(offs, offs, indexing="ij"))
    spots = np.column_stack((at[0] + dx, at[1] + dy))
    yaws = at[2] + np.radians(np.arange(-4, 5))
    found = np.array([walls.score(_turned(cells, a)[None] + spots[:, None], FINE_SIGMA_M) for a in yaws])
    k, s = np.unravel_index(int(found.argmax()), found.shape)
    return (*spots[s], yaws[k])


def carry(old, new, at) -> tuple:
    """old로 알던 것이 사실 new였을 때, 같은 틀에서 at으로 알던 자세의 참 자세."""
    turn = new[2] - old[2]
    c, s = math.cos(turn), math.sin(turn)
    dx, dy = at[0] - old[0], at[1] - old[1]
    return (new[0] + dx * c - dy * s, new[1] + dx * s + dy * c, math.remainder(at[2] + turn, math.tau))
