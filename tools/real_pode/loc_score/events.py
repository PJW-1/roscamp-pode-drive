"""채점에 쓰는 구간: 코너(바퀴 기록으로 찾음)와 코너 뒤."""
import math

import bagdata as bd
import numpy as np

W_MIN, JOIN, TURN_MIN = 0.2, 0.5, math.radians(30)  # rad/s, s, rad
BEFORE, AFTER, TAIL = 0.3, 0.5, 3.0                 # s


def corners(d, t0=0.0, t1=math.inf):
    """[(시작, 끝, 바퀴 회전량 rad)]. 같은 쪽으로 도는 구간만 잇는다."""
    wheel = getattr(d, "wheel", d.odom)  # odom을 EKF로 바꿔 채점해도 코너는 바퀴 기록으로 찾는다
    t, w = wheel[:, 0], wheel[:, 5]
    th = np.unwrap(wheel[:, 3])
    out, cur = [], None
    for k in np.where(np.abs(w) > W_MIN)[0]:
        if cur and t[k] - t[cur[1]] <= JOIN and np.sign(w[k]) == cur[2]:
            cur[1] = k
        else:
            cur = [k, k, np.sign(w[k])]
            out.append(cur)
    ev = [(t[a], t[b], th[b] - th[a]) for a, b, _ in out]
    return [e for e in ev if abs(e[2]) >= TURN_MIN and e[0] - BEFORE >= t0 and e[1] + AFTER <= t1]


def after(ev):
    """코너마다 코너 뒤 구간 (시작, 끝). 다음 코너가 시작하면 거기서 끝낸다."""
    nxt = [e[0] for e in ev[1:]] + [math.inf]
    return [(e[1], min(e[1] + TAIL, n)) for e, n in zip(ev, nxt) if n > e[1]]


def turned(tt, yaw, ev):
    """코너마다 시작 0.3 s 전부터 끝 0.5 s 뒤까지의 회전량(rad). 방향은 풀린 값이어야 한다."""
    return np.array([np.interp(e[1] + AFTER, tt, yaw) - np.interp(e[0] - BEFORE, tt, yaw) for e in ev])


def truth_yaw(T):
    ok = T[:, 6] > 0
    return T[ok, 0], np.unwrap(bd.wrap(T[ok, 3]))
