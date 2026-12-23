"""융합 추적 (scan_follow), 카메라 모델 (vision_all), 재는 도구 (track_gap) 의 시험. Isaac 없이 돈다.
    python -m pytest learning/store_arena/test_scan_follow.py -q"""

import importlib.util
import math
import os
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import scan_follow as sf  # noqa: E402
import track_gap as tg  # noqa: E402
import vision_all  # noqa: E402
import vision_sim as vsim  # noqa: E402

spec_ = importlib.util.spec_from_file_location("real_tracks", os.path.join(HERE, "fixtures", "real_tracks_ce0122630.py"))
real = importlib.util.module_from_spec(spec_)
spec_.loader.exec_module(real)

P = sf.FollowParams()
RAYS = 360
WALL = torch.tensor([[-0.5, -1.0, -0.4, 1.0]])  # 로봇 뒤 0.4 m 의 벽


def f64(*v):
    return torch.tensor(v, dtype=torch.float64)


def labels(fol, t, items):
    """items: [(x, y, 사람인가)] 한 env."""
    k = max(len(items), 1)
    xy, person, on = torch.zeros(1, k, 2), torch.zeros(1, k, dtype=torch.bool), torch.zeros(1, k, dtype=torch.bool)
    for i, (x, y, p) in enumerate(items):
        xy[0, i], person[0, i], on[0, i] = torch.tensor([x, y]), p, True
    fol.labels(f64(t), xy, person, on)


def scan(fol, t, points):
    k = max(len(points), 1)
    xy, good = torch.zeros(1, k, 2), torch.zeros(1, k, dtype=torch.bool)
    for i, p in enumerate(points):
        xy[0, i], good[0, i] = torch.tensor(p), True
    fol.scan(f64(t), xy, good)


def born(fol, x=1.0, y=0.0, t0=0.0, n=6):
    """카메라와 라이다가 함께 본 사람 하나."""
    for i in range(n):
        labels(fol, t0 + 0.1 * i, [(x, y, True)])
        scan(fol, t0 + 0.1 * i + 0.01, [(x, y)])
    return t0 + 0.1 * (n - 1) + 0.01


def test_same_filter_as_the_real_tracker():
    fol = sf.ScanFollow(1, "cpu")
    kf = real.CVKalman(real.TrackParams())
    rng = np.random.default_rng(3)
    labels(fol, 0.0, [(1.0, 0.5, True)])
    kf.initialize(np.array([1.0, 0.5]), 0.0)
    for i in range(1, 40):
        t = 0.1 * i
        z = np.array([1.0 - 0.08 * t, 0.5 + 0.03 * t]) + rng.normal(0, 0.01, 2)
        z32 = torch.tensor(z, dtype=torch.float32)
        scan(fol, t, [tuple(z32.tolist())])
        kf.update(z32.double().numpy(), t)
        assert np.allclose(fol.x[0].numpy(), kf.x, atol=1e-9)
        assert np.allclose(fol.P[0].numpy(), kf.P, atol=1e-9)


def test_keeps_the_person_after_the_camera_loses_them():
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol)
    for i in range(1, 51):  # 5 s 동안 라이다만: 0.1 m/s 로 옆으로 걷는다
        scan(fol, t + 0.1 * i, [(1.0, 0.01 * i), (0.3, -0.8)])
    now = t + 5.0
    xy, vel, valid, cam_age = fol.state(f64(now))
    assert bool(valid[0]) and torch.allclose(xy[0], torch.tensor([1.0, 0.5], dtype=torch.float64), atol=0.02)
    assert abs(float(vel[0, 1]) - 0.1) < 0.01 and 5.0 <= float(cam_age[0]) < 5.2


def test_dropped_half_a_second_after_the_lidar_loses_them_too():
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol)
    scan(fol, t + 0.5, [])
    assert bool(fol.state(f64(t + 0.5))[2][0])
    scan(fol, t + 0.6, [])
    assert not bool(fol.has[0])


def test_a_box_called_person_now_and_then_is_not_a_person():
    fol = sf.ScanFollow(1, "cpu")
    seq = [True, False, False, False, True, False, False, True, False, False, False, True]
    for i, person in enumerate(seq):
        labels(fol, 0.1 * i, [(0.6, 0.2, person)])
        scan(fol, 0.1 * i + 0.01, [(0.6, 0.2)])
        assert not bool(fol.state(f64(0.1 * i + 0.02))[2][0])


def test_a_mislabelled_box_does_not_steal_the_track():
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol)
    for i in range(1, 31):  # 사람은 화면 밖, 카메라는 상자만 본다: 가끔 두 번 이어 사람이라고 부른다
        labels(fol, t + 0.1 * i - 0.05, [(0.6, 0.6, i % 6 in (0, 1))])
        scan(fol, t + 0.1 * i, [(1.0, 0.0), (0.6, 0.6)])
    xy, _, valid, _ = fol.state(f64(t + 3.0))
    assert bool(valid[0]) and abs(float(xy[0, 0]) - 1.0) < 0.02


def test_moves_to_a_person_seen_again_and_again_elsewhere():
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol)
    for i in range(1, 16):
        labels(fol, t + 0.1 * i - 0.05, [(0.6, 0.6, True)])
        scan(fol, t + 0.1 * i, [(1.0, 0.0), (0.6, 0.6)])
    xy, _, valid, _ = fol.state(f64(t + 1.5))
    assert bool(valid[0]) and abs(float(xy[0, 0]) - 0.6) < 0.02


def test_late_labels_are_compared_with_where_the_person_was():
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol)
    v = 0.5  # 빠른 사람: 0.4 s 늦은 검출은 지금 자리에서 0.2 m 떨어져 있다
    for i in range(1, 21):
        scan(fol, t + 0.1 * i, [(1.0, v * 0.1 * i)])
        if i > 4:
            labels(fol, t + 0.1 * (i - 4), [(1.0, v * 0.1 * (i - 4), True)])
    assert int(fol.far[0]) == 0 and abs(float(fol.state(f64(t + 2.0))[3][0]) - 0.4) < 1e-6


def one_scan(objects, yaw=0.0):
    """로봇이 원점, 원기둥 [(x, y, r)] 과 WALL 을 본 스캔 → (거리, 점, 각)."""
    ang = torch.deg2rad(-180.0 + torch.arange(RAYS).float())[None] + yaw
    r = tg.raycast_rects(torch.zeros(1, 2), torch.tensor([yaw]), WALL, max_range=3.0)
    for x, y, rad in objects:
        r = torch.minimum(r, tg.ray_cylinder(torch.zeros(1, 2), ang, torch.tensor([[x, y]]), rad))
    pts = torch.where(torch.isfinite(r), r, 1e6)[..., None] * torch.stack((torch.cos(ang), torch.sin(ang)), -1)
    return r, pts


def test_map_and_robots_are_explained_away_and_the_person_stays():
    r, pts = one_scan([(0.6, 0.3, 0.04), (0.5, -0.4, 0.06)])
    ok = sf.unexplained(r, pts, WALL, torch.tensor([[[0.5, -0.4]]]), torch.ones(1, 1, dtype=torch.bool), P)
    near, good = sf.cluster_points(r, pts, ok, P)
    got = near[good]
    assert len(got) == 1
    u = torch.tensor([0.6, 0.3])
    assert (got[0] - u * (1 - 0.04 / float(u.norm()))).norm() < 0.01


def test_a_cluster_across_the_first_and_last_ray_is_one():
    ang = torch.deg2rad(-180.0 + torch.arange(RAYS).float())[None]
    r = tg.ray_cylinder(torch.zeros(1, 2), ang, torch.tensor([[-0.6, 0.0]]), 0.04)
    pts = torch.where(torch.isfinite(r), r, 1e6)[..., None] * torch.stack((torch.cos(ang), torch.sin(ang)), -1)
    _, good = sf.cluster_points(r, pts, torch.isfinite(r), P)
    assert int(good.sum()) == 1


def test_wide_and_single_point_clusters_are_left_out():
    r = torch.full((1, RAYS), float("inf"))
    r[0, 100:140] = 0.8  # 40° × 0.8 m = 0.55 m
    r[0, 250] = 0.5
    ang = torch.deg2rad(-180.0 + torch.arange(RAYS).float())[None]
    pts = torch.where(torch.isfinite(r), r, 1e6)[..., None] * torch.stack((torch.cos(ang), torch.sin(ang)), -1)
    _, good = sf.cluster_points(r, pts, torch.isfinite(r), P)
    assert int(good.sum()) == 0


def test_envs_do_not_mix():
    fol = sf.ScanFollow(2, "cpu")
    xy = torch.tensor([[[1.0, 0.0]], [[0.5, 0.5]]])
    on = torch.tensor([[True], [False]])
    for i in range(6):
        t = f64(0.1 * i, 0.1 * i)
        fol.labels(t, xy, torch.ones(2, 1, dtype=torch.bool), on)
        fol.scan(t + 0.01, xy, torch.ones(2, 1, dtype=torch.bool))
    assert fol.state(f64(0.55, 0.55))[2].tolist() == [True, False]
    fol.reset([0])
    assert fol.has.tolist() == [False, False]


def test_camera_model_gives_every_visible_object_of_the_frame():
    n, k = 400, 3
    cam = vision_all.VisionAll(n, k, 0.05, "cpu", 5)
    cam.reset(torch.arange(n))
    dist = torch.tensor([0.5, 0.8, 1.2]).expand(n, -1)
    kind = torch.tensor([vsim.PERSON, vsim.CART, vsim.PERSON]).expand(n, -1)
    on_, person_ = [], []
    for s in range(200):
        got, _, on, person, _, _ = cam.step(torch.full((n,), s), dist, torch.zeros(n, k), torch.ones(n, k, dtype=torch.bool), kind)
        on_.append(on[got])
        person_.append(person[got])
    on, person = torch.cat(on_), torch.cat(person_)
    assert on[:, 2].sum() == 0  # 1.0 m 밖
    assert abs(float(on[:, 0].float().mean()) - 0.825) < 0.02  # 놓침 5 ~ 30 %
    assert bool((on[:, 0] & on[:, 1]).any())
    assert abs(float(person[on[:, 0], 0].float().mean()) - 0.90) < 0.02  # 오분류 5 ~ 15 %
    assert abs(float(person[on[:, 1], 1].float().mean()) - 0.10) < 0.02


def test_survival_counts_only_losses():
    s = tg.survival([(0.4, True), (1.0, False), (2.5, True), (4.0, False)])
    assert s[0.5][0] == 0.75 and s[2.0][0] == 0.75 and s[3.0][0] == 0.375
    assert math.isclose(tg.survival([(1.0, False)] * 3)[5.0][0], 1.0)


def test_straighten_undoes_the_spin():
    w = torch.tensor([1.0])
    skew = w[:, None] * tg.SPIN_S * (torch.arange(tg.RAYS) / tg.RAYS - 0.5)
    rel = tg.ray_angles(tg.RAYS)[None]
    assert torch.allclose(tg.straighten(rel - skew, w), rel, atol=1e-6)


def test_one_camera_box_on_two_clusters_keeps_the_track():
    """실물: 화면 상자 하나가 깊이가 다른 두 덩어리에 사람을 붙인다 (검출은 각도로만 짝지음)."""
    fol = sf.ScanFollow(1, "cpu")
    for i in range(30):
        labels(fol, 0.1 * i, [(0.4, 0.0, True), (1.0, 0.05, True)])
        scan(fol, 0.1 * i + 0.01, [(0.4, 0.0), (1.0, 0.05)])
        xy, _, _, _ = fol.state(f64(0.1 * i + 0.02))
        assert abs(float(xy[0, 0]) - 0.4) < 0.02


def test_unknown_clusters_do_not_vote():
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol)
    before = fol.vote.clone()
    fol.labels(f64(t + 0.1), torch.tensor([[[1.0, 0.0]]]), torch.zeros(1, 1, dtype=torch.bool),
               torch.ones(1, 1, dtype=torch.bool), det_named=torch.zeros(1, 1, dtype=torch.bool))
    assert torch.equal(fol.vote, before)
