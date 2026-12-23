"""청소 로봇이 우리일 때의 경로표: 청소 바퀴 (cleaner_spec.clean_lap) 를 2.5 m 토막으로 나눈 것 (상자 없음).

토막마다 시작과 목표 노드 하나씩인 route_spec.Routes 로 만들어 Isaac env 와 lite_env 가 같이 쓴다.
후진으로 자리에 들어가는 마지막 구간은 뺀다 (토막은 앞으로 가는 구간만).
"""

from __future__ import annotations

import cleaner_spec as cln
import numpy as np
import route_spec as rs

STEP_M = 0.025  # 경로점 간격
LEG_M = 2.5  # 토막 길이
EVERY_M = 0.1  # 토막 시작점 간격


def resample(p, step=STEP_M) -> np.ndarray:
    p = np.asarray(p, float)
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))))
    q = np.linspace(0.0, s[-1], max(round(s[-1] / step), 1) + 1)
    return np.column_stack([np.interp(q, s, p[:, i]) for i in (0, 1)])


def legs(site) -> np.ndarray:
    """(R, L, 2) 토막들."""
    lap = cln.clean_lap(site)
    ahead = np.concatenate(([True], ~np.asarray(lap.reverse)))[: len(lap.pts)]  # 후진 구간의 점은 뺀다
    pts = resample(np.asarray(lap.pts)[ahead])
    k = round(LEG_M / STEP_M)
    return np.stack([pts[i : i + k + 1] for i in range(0, len(pts) - k, round(EVERY_M / STEP_M))])


def build(spec, site) -> rs.Routes:
    p = legs(site)
    r, k = len(p), len(spec.obstacle_sizes)
    cum = np.concatenate((np.zeros((r, 1)), np.linalg.norm(np.diff(p, axis=1), axis=-1).cumsum(1)), 1)
    ends = np.stack((p[:, 0], p[:, -1]), 1).reshape(-1, 2)
    names = [f"clean{i}{e}" for i in range(r) for e in ("a", "b")]
    return rs.Routes(
        node_names=names, pairs=[(2 * i, 2 * i + 1) for i in range(r)], node_xy=ends, layouts=1,
        obstacle_sizes=tuple(float(s) for s in spec.obstacle_sizes), obstacle_xy=np.full((r, k, 2), np.nan),
        path=p, npts=np.full(r, p.shape[1]), cum=cum, total=cum[:, -1],
        obstacle_region=np.full((r, k), -1), obstacle_gap=np.full((r, k), np.nan),
    )
