"""채점 도구 시험: 지도에서 만든 스캔 · 손으로 만든 주행으로 확인한다(bag · ROS 안 씀)."""
import math
from types import SimpleNamespace

import bagdata as bd
import events as ev
import numpy as np
import real_check as rc
import score as sc
import truth as tr

F = tr.Field()


def drive(w=0.0, n=40, order=tr.BEAM_ORDER):
    """제자리에서 w(rad/s)로 도는 로봇. 빔은 order 차례로 찍힌다."""
    t = 100 + np.arange(0, n * 0.1 + 0.3, 1 / 30)
    odom = np.zeros((len(t), 7))
    odom[:, 0], odom[:, 3], odom[:, 5] = t, w * (t - 100), w
    m = 720
    head = (-math.pi, 2 * math.pi / m)
    start = np.array([0.5, 0.55, 0.3])
    f = np.arange(m) / m
    rg, st = [], []
    for k in range(n):
        t0 = 100 + 0.1 * k
        yaw = start[2] + w * (t0 - 100 + 0.1 * (f if order > 0 else 1 - f))
        a = head[0] + head[1] * np.arange(m) + math.pi
        ox, oy = start[0] + tr.LIDAR_X * np.cos(yaw), start[1] + tr.LIDAR_X * np.sin(yaw)
        s = np.full(m, 0.05)
        for _ in range(300):
            s = s + np.maximum(F.at(ox + s * np.cos(yaw + a), oy + s * np.sin(yaw + a))[0], 0)
        rg.append(s)
        st.append((t0, 0.1, t0 + 0.1))
    return SimpleNamespace(odom=odom, scan_t=np.array(st), ranges=np.array(rg), head=np.array(head),
                           m2o=np.array([[99.0, *(start + [0.02, -0.02, 0.05]), 99.0]])), start


def test_fit_recovers_pose_while_turning():
    d, start = drive(w=1.0)
    T = tr.run(d, F, sel=range(0, 40, 8))
    want = start[2] + 1.0 * (T[:, 0] - 100)
    assert (T[:, 6] == 1).all()
    assert np.hypot(T[:, 1] - start[0], T[:, 2] - start[1]).max() < 0.005
    assert np.abs(np.degrees(bd.wrap(T[:, 3] - want))).max() < 0.5


def test_smear_shows_when_not_flattened():
    d, start = drive(w=1.0)
    T = tr.run(d, F, order=0, sel=[16])
    err = math.degrees(float(bd.wrap(T[0, 3] - start[2] - (T[0, 0] - 100))))
    assert err > 1.5  # 펴지 않으면 도는 쪽으로 앞선 자세가 나온다


def test_outer_wall_face_is_not_a_match():
    """벽 바깥 면은 맞은 것으로 세지 않는다."""
    assert F.at(np.array([-0.05]), np.array([0.5]))[0][0] < -0.03


def test_corner_and_after():
    t = 100 + np.arange(0, 10, 1 / 30)
    w = np.where((t > 102) & (t < 104), 0.8, 0.0)
    odom = np.zeros((len(t), 7))
    odom[:, 0], odom[:, 3], odom[:, 5] = t, np.cumsum(w) / 30, w
    E = ev.corners(SimpleNamespace(odom=odom))
    assert len(E) == 1 and abs(E[0][2] - 1.6) < 0.1
    a, b = ev.after(E)[0]
    assert abs(a - 104) < 0.1 and abs(b - a - ev.TAIL) < 1e-6


def test_lost_of_nothing_is_zero():
    assert sc.lost(np.zeros((0, 5))) == 0


def test_lost_needs_two_seconds():
    t = np.arange(0, 10, 0.1)
    E = np.zeros((len(t), 5))
    E[:, 0] = t
    E[20:35, 1] = 0.3
    assert sc.lost(E) == 0
    E[50:80, 3] = math.radians(30)
    assert sc.lost(E) == 1
    assert sc.lost(np.delete(E, range(60, 70), 0)) == 0  # 1 s 빠진 앞뒤를 잇지 않는다


def test_verdict_allows_two_standard_errors():
    """늘지 않음: 차이가 표준오차의 2배 이하."""
    base = [1.0, 2.0, 3.0, 2.0]  # 평균 2, 표준오차 0.41
    assert rc.verdict(base, base)[2]
    assert rc.verdict([x + 1.0 for x in base], base)[2]
    assert not rc.verdict([x + 1.5 for x in base], base)[2]
    assert rc.verdict([x - 1.5 for x in base], base)[2]


def test_corner_is_read_from_the_wheels_when_odom_is_the_ekf():
    """EKF odom을 채점해도 코너 구간은 바퀴 기록에서 찾는다."""
    t = 100 + np.arange(0, 10, 1 / 30)
    wheel = np.zeros((len(t), 7))
    wheel[:, 0], wheel[:, 5] = t, np.where((t > 102) & (t < 104), 0.8, 0.0)
    wheel[:, 3] = np.cumsum(wheel[:, 5]) / 30
    still = np.zeros((len(t), 7))
    still[:, 0] = t
    assert ev.corners(SimpleNamespace(odom=still)) == []
    assert len(ev.corners(SimpleNamespace(odom=still, wheel=wheel))) == 1
