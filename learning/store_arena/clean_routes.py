"""청소 로봇이 우리일 때의 경로표: 청소 바퀴 (cleaner_spec.clean_lap) 를 2.5 m 토막으로 나눈 것 (상자 없음).

토막마다 시작과 목표 노드 하나씩인 route_spec.Routes 로 만들어 Isaac env 와 lite_env 가 같이 쓴다.
후진으로 자리에 들어가는 마지막 구간은 뺀다 (토막은 앞으로 가는 구간만).
"""

from __future__ import annotations

import cleaner_spec as cln
import numpy as np
import route_spec as rs
import torch

STEP_M = 0.025  # 경로점 간격
LEG_M = 2.5  # 토막 길이
EVERY_M = 0.1  # 토막 시작점 간격
SHARE, MEET_SHARE = 0.5, 0.5  # 학습 섞음: 청소 토막의 몫, 그 가운데 S+ 사람을 만날 수 있는 토막의 몫
YAW_JITTER = 0.35  # 학습에서 청소 토막의 출발 방향 흔들림 (줄 위에서 줄을 보고 출발한다)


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


def join(carry: rs.Routes, clean: rs.Routes) -> rs.Routes:
    """운반 경로표 뒤에 청소 토막을 붙인 표 하나. 토막은 운반의 배치 수만큼 되풀이한다 (경로 번호 = 쌍 x 배치)."""
    m, base = carry.layouts, len(carry.node_names)
    long = max(carry.path.shape[1], clean.path.shape[1])

    def pad(a):
        more = long - a.shape[1]
        return np.concatenate([a] + [a[:, -1:]] * more, 1) if more else a

    def both(name, fit=lambda a: a):
        return np.concatenate((fit(getattr(carry, name)), np.repeat(fit(getattr(clean, name)), m, 0)))

    return rs.Routes(
        node_names=carry.node_names + clean.node_names, pairs=carry.pairs + [(a + base, b + base) for a, b in clean.pairs],
        node_xy=np.concatenate((carry.node_xy, clean.node_xy)), layouts=m, obstacle_sizes=carry.obstacle_sizes,
        obstacle_xy=both("obstacle_xy"), path=both("path", pad), npts=both("npts"), cum=both("cum", pad), total=both("total"),
        regions=carry.regions, obstacle_region=both("obstacle_region"), obstacle_gap=both("obstacle_gap"),
    )


def is_clean(r: rs.Routes) -> np.ndarray:
    """경로마다 청소 토막인지 (R,)."""
    return np.repeat([r.node_names[a].startswith("clean") for a, _ in r.pairs], r.layouts)


def draw(n: int, clean, meets, u):
    """학습 섞음의 (청소 토막인지, 그 경로 번호) (n,). clean, meets (R,): 토막인지, 그 토막에서 S+ 사람을 만날 수 있는지. u (n, 3) 균등 난수."""
    every, some = torch.nonzero(clean)[:, 0], torch.nonzero(clean & meets)[:, 0]
    if not len(some):
        raise ValueError("no cleaning leg meets the S+ person (mover_splus_prob > 0 is needed)")

    def pick(ids):
        return ids[(u[:, 2] * len(ids)).long().clamp(max=len(ids) - 1)]

    return u[:, 0] < SHARE, torch.where(u[:, 1] < MEET_SHARE, pick(some), pick(every))


def mix(route, yaw, corner, handover, w0, clean, meets, heading, u):
    """운반으로 뽑은 출발 (n,) 의 반쯤을 청소 토막의 출발로 바꾼다. heading(경로 번호) → 출발 방향, u (n, 6) 균등 난수.
    운반으로 남을 자리에 청소 토막이 뽑혀 있었으면 운반 경로를 다시 뽑고, 그 경로를 보고 정한 방향 · 구석 · 인계 표시도 버린다."""
    on, leg = draw(len(route), clean, meets, u[:, :3])
    carry = torch.nonzero(~clean)[:, 0]
    again = carry[(u[:, 3] * len(carry)).long().clamp(max=len(carry) - 1)]
    keep = ~on & ~clean[route]
    route = torch.where(on, leg, torch.where(keep, route, again))
    yaw = torch.where(on, heading(route) + (2 * u[:, 5] - 1) * YAW_JITTER, torch.where(keep, yaw, (2 * u[:, 4] - 1) * torch.pi))
    return route, yaw, corner & keep, handover & keep, torch.where(keep, w0, 0.0)
