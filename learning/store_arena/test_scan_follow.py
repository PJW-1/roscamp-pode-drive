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


def scan(fol, t, points, origin=None):
    k = max(len(points), 1)
    xy, good = torch.zeros(1, k, 2), torch.zeros(1, k, dtype=torch.bool)
    for i, p in enumerate(points):
        xy[0, i], good[0, i] = torch.tensor(p), True
    fol.scan(f64(t), xy, good, None if origin is None else torch.tensor([origin], dtype=torch.float64))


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


def test_a_wide_cluster_across_the_first_and_last_ray_is_left_out():
    r = torch.full((1, RAYS), float("inf"))
    r[0, :25] = r[0, -25:] = 0.8  # 50 도 × 0.8 m = 0.7 m
    ang = torch.deg2rad(-180.0 + torch.arange(RAYS).float())[None]
    pts = torch.where(torch.isfinite(r), r, 1e6)[..., None] * torch.stack((torch.cos(ang), torch.sin(ang)), -1)
    _, good = sf.cluster_points(r, pts, torch.isfinite(r), P)
    assert int(good.sum()) == 0


def test_rare_far_labels_with_nothing_between_do_not_add_up():
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol)
    for i in range(1, 80):  # 2 s 에 한 번 저쪽을 사람이라고 부르고, 사이에는 아무 검출도 없다
        if i % 20 == 0:
            labels(fol, t + 0.1 * i - 0.05, [(0.6, 0.6, True)])
        scan(fol, t + 0.1 * i, [(1.0, 0.0), (0.6, 0.6)])
        if i % 5 == 0:
            assert int(fol.far[0]) <= 1
    xy, _, valid, _ = fol.state(f64(t + 7.9))
    assert bool(valid[0]) and abs(float(xy[0, 0]) - 1.0) < 0.02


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


def test_survival_says_nothing_past_the_last_watched_time():
    s = tg.survival([(1.0, False)] * 3)
    assert s[0.5][0] == 1.0 and s[3.0] is None and s[5.0] is None


def fake_log(rows, dt=0.1):
    """한 env 의 기록: rows [(cam, valid, err, rays, dist)] → track_gap.score 의 입력."""
    a = np.array(rows, float)
    t = len(a)
    return {"cam": a[:, :1] > 0, "valid": a[:, 1:2] > 0, "err": a[:, 2:3], "rays": a[:, 3:4], "dist": a[:, 4:5], "on": np.ones((t, 1), bool),
            "new": np.arange(t)[:, None] == 0, "verr": np.zeros((t, 1)), "ever": np.cumsum(a[:, :1], 0) > 0, "camvalid": a[:, :1] > 0, "dt": dt}


def test_time_after_the_track_is_lost_still_counts():
    g = fake_log([(1, 1, 0, 5, 0.5)] * 5 + [(0, 1, 0, 5, 0.5)] * 10 + [(0, 0, 9, 5, 0.5)] * 30)
    s = tg.score(g)
    assert s["off_s"] == 4.0 and s["ok_share"][0] == 0.25


def test_hidden_or_far_ends_the_watch_at_once():
    for row in ((0, 1, 0, 0, 0.5), (0, 1, 0, 5, 1.1)):
        g = fake_log([(1, 1, 0, 5, 0.5)] * 5 + [(0, 1, 0, 5, 0.5)] * 10 + [row] * 5 + [(0, 0, 9, 5, 0.5)] * 5)
        ev = tg.events_of(g)
        assert len(ev) == 1 and ev[0][1] is False and abs(ev[0][0] - 1.0) < 1e-9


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


def test_fitted_velocity_follows_a_turn_sooner():
    """돌아선 사람: 짧은 구간을 맞춘 속도는 0.5 s 안에 부호가 바뀌고, 곧게 걷는 동안은 칼만만큼 정확하다."""
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol)
    sign_kal = sign_fit = None
    y = 0.0
    for i in range(1, 60):
        v = 0.1 if i <= 30 else -0.1
        y += 0.1 * v
        scan(fol, t + 0.1 * i, [(1.0, y)])
        now = f64(t + 0.1 * i)
        kal, fit = fol.state(now)[1][0], fol.fitted(now)[1][0]
        if i == 30:
            assert abs(float(fit[1]) - 0.1) < 0.01
        if i > 30:
            sign_kal = sign_kal or (i if kal[1] < -0.03 else None)
            sign_fit = sign_fit or (i if fit[1] < -0.03 else None)
    assert sign_fit - 30 <= 5 and sign_fit < sign_kal


def test_fitted_state_is_only_as_valid_as_the_track():
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol)
    assert bool(fol.fitted(f64(t))[2][0]) == bool(fol.state(f64(t))[2][0])
    fol.reset([0])
    assert not bool(fol.fitted(f64(t))[2][0])


def test_fitted_velocity_is_of_the_centre_not_the_near_face():
    """가까이서 옆으로 걷는 사람: 가장 가까운 면은 로봇 쪽으로 돌아가므로 중심보다 느리게 움직인다."""
    fol = sf.ScanFollow(1, "cpu")
    robot, r = np.zeros(2), fol.p.person_r

    def near(c):
        u = np.asarray(c) / np.linalg.norm(c)
        return tuple(np.asarray(c) - r * u)

    t = 0.0
    for i in range(12):
        t = 0.1 * i
        labels(fol, t, [(*near((0.15, -0.1)), True)])
        scan(fol, t, [near((0.15, -0.1))], origin=robot)
    for i in range(1, 21):
        c = (0.15, -0.1 + 0.01 * i)
        scan(fol, t + 0.1 * i, [near(c)], origin=robot)
    xy, vel, _, _ = fol.fitted(f64(t + 2.0))
    assert abs(float(vel[0, 1]) - 0.1) < 0.004 and np.linalg.norm(xy[0].numpy() - c) < 0.004
    assert float(fol.state(f64(t + 2.0))[1][0, 1]) < 0.09  # 가까운 면의 속도는 느리다


def world(fol, t, objects, robot=(0.0, 0.0), label=()):
    """원기둥 objects [(x, y, r)] 이 있는 곳에서 스캔 한 번. label: 카메라가 사람이라고 알린 자리."""
    if label:
        labels(fol, t, [(*q, True) for q in label])
    origin = torch.tensor([robot], dtype=torch.float32)
    ang = -math.pi + torch.arange(360) * (2 * math.pi / 360)
    r = torch.full((1, 360), 3.0)
    for x, y, rad in objects:
        r = torch.minimum(r, tg.ray_cylinder(origin, ang[None], torch.tensor([[x, y]]), rad))
    pts = origin[:, None] + r[..., None] * torch.stack((torch.cos(ang), torch.sin(ang)), -1)[None]
    ok = r < 2.0
    ok = fol.moving_only(pts, ok, r, origin, torch.zeros(1))
    near, good = sf.cluster_points(r, pts, ok, fol.p)
    fol.scan(f64(t), near, good, origin)


def still_follow():
    return sf.ScanFollow(1, "cpu", still=sf.StillMap(1, (-1.0, -1.0, 1.0, 1.0), "cpu"))


def test_a_person_turning_next_to_a_box_keeps_the_track():
    """상자에 붙어 한 덩어리로 보일 만큼 걸어갔다가 돌아서는 사람: 상자를 외우지 않으면 추적이 상자에 남는다."""
    box, errs = (0.45, 0.20, 0.05), []
    for fol in (sf.ScanFollow(1, "cpu"), still_follow()):
        for i in range(15):
            world(fol, 0.1 * i, [box])
        y, v, t = -0.2, 0.1, 1.5
        for i in range(70):
            t = 1.5 + 0.1 * i
            v = -0.1 if y >= 0.12 else v
            y += 0.1 * v
            world(fol, t, [box, (0.5, y, 0.04)], label=[(0.46, y)] if i < 8 else ())
        errs.append(float((fol.x[0, :2] - torch.tensor([0.46, y])).norm()) if bool(fol.has[0]) else 9.0)
    assert errs[0] > 0.3 and errs[1] < 0.05


def test_someone_standing_long_before_the_camera_sees_them_is_still_followed():
    fol = still_follow()
    for i in range(20):
        world(fol, 0.1 * i, [(0.5, 0.0, 0.04)])
    assert bool(fol.still.seen(torch.tensor([[[0.46, 0.0]]]))[0, 0]) and not bool(fol.has[0])
    for i in range(20, 60):
        world(fol, 0.1 * i, [(0.5, 0.0, 0.04)], label=[(0.46, 0.0)] if i < 30 else ())
    assert bool(fol.has[0]) and not bool(fol.still.seen(torch.tensor([[[0.46, 0.0]]]))[0, 0])


def test_a_place_that_empties_is_forgotten_and_envs_reset_alone():
    fol = still_follow()
    for i in range(20):
        world(fol, 0.1 * i, [(0.5, 0.0, 0.04)])
    for i in range(20, 32):
        world(fol, 0.1 * i, [(0.9, 0.0, 0.04)])
    assert not bool(fol.still.seen(torch.tensor([[[0.46, 0.0]]]))[0, 0])
    two = sf.StillMap(2, (-1.0, -1.0, 1.0, 1.0), "cpu")
    two.count[:] = 12.0
    two.reset(torch.tensor([True, False]))
    assert float(two.count[0].max()) == 0.0 and float(two.count[1].min()) == 12.0


def test_a_box_uncovered_as_the_person_turns_does_not_take_the_track():
    """돌아서는 순간 드러난 상자: 칼만 예측은 아직 앞으로 가고 있어 상자가 더 가깝지만, 직전에 잰 자리는 사람이다."""
    far = []
    for last_s in (0.0, 0.15):
        fol = sf.ScanFollow(1, "cpu", sf.FollowParams(last_s=last_s))
        t = born(fol, 1.0, 0.0)
        y = 0.0
        for i in range(1, 41):
            v = 0.12 if i <= 20 else -0.12
            y += 0.1 * v
            scan(fol, t + 0.1 * i, [(1.0, y)] + ([(1.0, 0.30)] if i >= 20 else []))
        far.append(abs(float(fol.x[0, 1]) - y))
    assert far[0] > 0.2 and far[1] < 0.03


def test_after_a_gap_the_prediction_is_used_again():
    fol = sf.ScanFollow(1, "cpu")
    t = born(fol, 1.0, 0.0)
    for i in range(1, 16):
        scan(fol, t + 0.1 * i, [(1.0, 0.01 * i)])
    scan(fol, t + 1.9, [(1.0, 0.19), (1.0, 0.12)])  # 0.4 s 못 봄: 0.15 에 가까운 것이 아니라 0.19 에 온 것
    assert abs(float(fol.x[0, 1]) - 0.19) < 0.02


def walk_by(fol, v, label=(), n=25):
    for i in range(n):
        world(fol, 0.1 * i, [(0.4, -0.12 + 0.1 * v * i, 0.04)], label=[(*q,) for q in label])
    return fol.state(f64(0.1 * (n - 1)))


def test_something_moving_that_the_camera_never_named_is_a_person_only_when_asked():
    b = (-1.0, -1.0, 1.0, 1.0)
    off = walk_by(sf.ScanFollow(1, "cpu", still=sf.StillMap(1, b, "cpu")), 0.1)
    fol = sf.ScanFollow(1, "cpu", sf.FollowParams(movers=1), sf.StillMap(1, b, "cpu"))
    xy, vel, ok, _ = walk_by(fol, 0.1)
    assert not bool(off[2][0]) and bool(ok[0])
    assert abs(float(vel[0, 1]) - 0.1) < 0.03 and abs(float(xy[0, 1]) - 0.12) < 0.03


def test_something_standing_is_not_a_mover():
    fol = sf.ScanFollow(1, "cpu", sf.FollowParams(movers=1), sf.StillMap(1, (-1.0, -1.0, 1.0, 1.0), "cpu"))
    assert not bool(walk_by(fol, 0.0, n=60)[2][0]) and not bool(fol.has[0])


def test_the_camera_can_say_a_mover_is_not_a_person():
    fol = sf.ScanFollow(1, "cpu", sf.FollowParams(movers=1), sf.StillMap(1, (-1.0, -1.0, 1.0, 1.0), "cpu"))
    walk_by(fol, 0.1)
    y = float(fol.x[0, 1])
    for _ in range(4):
        labels(fol, 2.4, [(float(fol.x[0, 0]), y, False)])
    assert not bool(fol.has[0])


def test_a_mover_candidate_does_not_outlive_the_episode():
    fol = sf.ScanFollow(1, "cpu", sf.FollowParams(movers=1))
    walk_by(fol, 0.02, n=6)
    fol.reset(torch.tensor([0]))
    assert fol.c_t[0] < 0
