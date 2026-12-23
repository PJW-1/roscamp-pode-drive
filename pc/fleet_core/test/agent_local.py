"""시험용 local costmap: 참 자리의 물체를 로봇 둘레 2 x 2 m 창(odom 틀, 0.0125 m)의 치명 칸으로 찍는다.

실물 local costmap(nav2_params.yaml)과 같게: 금지 구역 필터가 없고, 로봇을 따라 움직이며, lidar가 맞은 칸만 치명이다.
odom은 참 자리(세계 좌표) 틀에서의 odom 자세 (x, y, yaw)다. 관제 지도와 세계가 어긋난 장면(위치 틀어짐)은
map_to_odom에 그 어긋남을 더해 준다.
"""
from __future__ import annotations

import math

import numpy as np
from fleet_core.traffic.zone.clean_avoid import LethalMap

RES, SIZE_M = 0.0125, 2.0
STEP_M = 0.006  # 물체 점 간격(칸보다 촘촘하게)
SKIN_M = 0.002  # 겉면에서 이만큼 안쪽 점을 찍는다(경계에 걸친 점이 앞 칸으로 넘어가지 않게)


def disc(x: float, y: float, r: float) -> np.ndarray:
    """둥근 물체의 겉과 속."""
    pts = [(x, y)]
    for ring in np.arange(STEP_M, r - SKIN_M + 1e-9, STEP_M):
        n = max(8, int(math.tau * ring / STEP_M))
        pts += [(x + ring * math.cos(math.tau * k / n), y + ring * math.sin(math.tau * k / n)) for k in range(n)]
    n = max(8, int(math.tau * r / STEP_M))
    pts += [(x + (r - SKIN_M) * math.cos(math.tau * k / n), y + (r - SKIN_M) * math.sin(math.tau * k / n))
            for k in range(n)]
    return np.array(pts)


def line(a, b) -> np.ndarray:
    n = max(1, int(math.ceil(math.dist(a, b) / STEP_M)))
    return np.array([(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)])


def outline(rect, skin: float = SKIN_M) -> np.ndarray:
    """네모(진열대)의 겉면. skin이 음수면 바깥쪽(경기장 벽)."""
    x0, y0, x1, y1 = rect[0] + skin, rect[1] + skin, rect[2] - skin, rect[3] - skin
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return np.vstack([line(corners[k], corners[(k + 1) % 4]) for k in range(4)])


def fixed_points(site) -> np.ndarray:
    """지도에 있는 것: 진열대 겉면과 경기장 벽."""
    return np.vstack([outline(site.bounds(), -SKIN_M), *(outline(s) for s in site.shelves)])


def local_costmap(robot, points, at: float = 0.0, odom=(0.0, 0.0, 0.0)) -> LethalMap:
    """robot 참 자리 (x, y) 둘레 창의 치명 칸 지도(odom 틀)."""
    ox, oy, th = odom
    c, s = math.cos(th), math.sin(th)

    def to_odom(p):
        d = np.atleast_2d(np.asarray(p, float)) - (ox, oy)
        return np.column_stack((d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c))
    rx, ry = to_odom(robot[:2])[0]
    n = round(SIZE_M / RES)
    x0, y0 = (math.floor((v - SIZE_M / 2) / RES) * RES for v in (rx, ry))
    cells = frozenset()
    if len(points):
        ij = np.floor((to_odom(points) - (x0, y0)) / RES).astype(int)
        ij = ij[((ij >= 0) & (ij < n)).all(axis=1)]
        cells = frozenset((ij[:, 1] * n + ij[:, 0]).tolist())
    return LethalMap(RES, x0, y0, n, n, cells, at)
