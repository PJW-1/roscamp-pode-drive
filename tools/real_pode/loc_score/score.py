"""AMCL이 낸 map → odom을 정답과 비교한다. 자세는 스캔 시각의 map → odom에 그 시각의 바퀴 odom을 이은 것."""
import math

import bagdata as bd
import events as ev
import numpy as np

LOST_M, LOST_RAD, LOST_S, GAP_S = 0.15, math.radians(20), 2.0, 0.5


def live(d):
    """녹화된 AMCL: 스캔마다 (시각, x, y, yaw)."""
    m = d.m2o[np.unique(np.round(d.m2o[:, 4], 3), return_index=True)[1]]
    return m[:, [4, 1, 2, 3]]


def errors(d, T, m2o):
    """스캔마다 (시각, 앞뒤 m, 옆 m, 방향 rad, 보정이 새로 들어갔는지). 정답 좌표로 본 AMCL - 정답."""
    ok = T[T[:, 6] > 0]
    j = np.searchsorted(ok[:, 0], m2o[:, 0] + 2e-3) - 1
    use = (j >= 0) & (np.abs(ok[np.maximum(j, 0), 0] - m2o[:, 0]) < 5e-3)
    m, q = m2o[use], ok[j[use], 1:4]
    est = bd.compose(m[:, 1:4], bd.interp_pose(m[:, 0], d.odom[:, 0], d.odom[:, 1:4]))
    e = bd.compose(bd.inverse(q), est)
    new = np.concatenate([[True], np.any(np.abs(np.diff(m[:, 1:4], axis=0)) > 1e-9, 1)])
    return np.column_stack([m[:, 0], e, new])


def lost(E):
    bad = (np.hypot(E[:, 1], E[:, 2]) > LOST_M) | (np.abs(E[:, 3]) > LOST_RAD)
    n, s, last = 0, None, E[0, 0]
    for t, b in zip(E[:, 0], bad):
        if s is not None and (not b or t - last > GAP_S):  # 채점이 빠진 동안은 잇지 않는다
            n += int(last - s >= LOST_S)
            s = None
        if b and s is None:
            s = t
        last = t
    if s is not None:
        n += int(last - s >= LOST_S)
    return n


def after_corner(d, E, t0=0.0, t1=math.inf):
    """코너 뒤 구간의 방향 오차(도)를 모두 모은다."""
    sp = ev.after(ev.corners(d, t0, t1))
    pick = np.zeros(len(E), bool)
    for a, b in sp:
        pick |= (E[:, 0] >= a) & (E[:, 0] <= b)
    return np.degrees(E[pick, 3])


def moving(d, E):
    v = np.interp(E[:, 0], d.odom[:, 0], np.abs(d.odom[:, 4]))
    return E[v > 0.02]


def summary(d, T, m2o, t0=0.0, t1=math.inf):
    E = errors(d, T, m2o)
    E = E[(E[:, 0] >= t0) & (E[:, 0] <= t1)]
    c, M = np.abs(after_corner(d, E, t0, t1)), moving(d, E)
    pos = 100 * np.hypot(E[:, 1], E[:, 2])
    return dict(corner50=np.median(c), corner90=np.percentile(c, 90), yaw50=np.degrees(np.median(np.abs(M[:, 3]))),
                yaw90=np.degrees(np.percentile(np.abs(M[:, 3]), 90)), pos50=np.median(pos),
                pos95=np.percentile(pos, 95), lost=lost(E), n_corner=len(c), updates=int(E[:, 4].sum()), c=c)


def line(s):
    return (f"코너 뒤 방향 {s['corner50']:.2f} / {s['corner90']:.2f} | 주행 방향 {s['yaw50']:.2f} / {s['yaw90']:.2f} |"
            f" 자리 {s['pos50']:.2f} / {s['pos95']:.2f} cm | 잃음 {s['lost']} | 갱신 {s['updates']}")
