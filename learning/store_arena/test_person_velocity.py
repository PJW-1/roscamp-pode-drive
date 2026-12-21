"""Person velocity block: the reference rule, its torch twin, the observation layout, mirror and widening.
Run: python -m pytest learning/store_arena/test_person_velocity.py -q (no Isaac)."""

import dataclasses
import importlib.util
import math
import os
import random
import subprocess
import sys

import numpy as np
import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))
import person_velocity as pv  # noqa: E402
import person_velocity_torch as pvt  # noqa: E402
import symmetry as sym  # noqa: E402
import task_spec as ts  # noqa: E402
import vision_sim as vsim  # noqa: E402
import widen_checkpoint as wc  # noqa: E402
from test_widen_checkpoint import (  # noqa: E402
    DEMOHISTSYM,
    RECIPE,
    forward,
    trained_recipe_checkpoint,
)

DT = 1.0 / 20.0


# ---- reference rule = the real node's CVKalman (copy of tracks.py at ce0122630) ----
spec_ = importlib.util.spec_from_file_location(
    "real_tracks_ce0122630", os.path.join(HERE, "fixtures", "real_tracks_ce0122630.py")
)
real = importlib.util.module_from_spec(spec_)
spec_.loader.exec_module(real)


def real_valid(kf, now, p):
    """Tracker.snapshot "valid" for one track (age from the node's now)."""
    age = now - kf.stamp
    return bool(kf.ready and 0.0 <= age <= p.max_age_s)


def test_constants_are_the_real_track_params():
    p = real.TrackParams()
    assert (pv.MEAS_STD, pv.ACCEL_STD, pv.INIT_VEL_STD, pv.MAX_AGE_S, pv.RESET_GAP_S, pv.MIN_SAMPLES,
            pv.MIN_DURATION_S, pv.GATE) == (p.measurement_std, p.accel_std, p.initial_velocity_std,
                                            p.max_age_s, p.reset_gap_s, p.min_samples, p.min_duration_s,
                                            p.gate)


HAND_STREAMS = {
    # (t, x, y) person detections in odom
    "walk": [(0.1 * k, 1.0 + 0.1 * 0.1 * k, 0.5 - 0.05 * 0.1 * k) for k in range(12)],
    "noisy_gaps": [(0.0, 0.0, 0.0), (0.1, 0.012, -0.004), (0.3, 0.03, 0.01), (0.35, 0.028, 0.02),
                   (0.5, 0.06, 0.01), (0.6, 0.065, 0.025), (0.9, 0.1, 0.03), (1.0, 0.11, 0.028)],
    "outlier": [(0.1 * k, 0.1 * 0.1 * k, 0.0) for k in range(6)] + [(0.6, 1.5, -1.0)]
               + [(0.1 * k, 0.1 * 0.1 * k, 0.0) for k in range(7, 10)],
    "reset_gap": [(0.1 * k, 0.0, 0.01 * k) for k in range(6)] + [(1.2, 0.3, 0.3), (1.3, 0.31, 0.3)],
}


@pytest.mark.parametrize("name", sorted(HAND_STREAMS))
def test_reference_matches_the_real_cvkalman(name):
    p = real.TrackParams()
    kf, ref = real.CVKalman(p), pv.PersonVelocityTracker()
    for t, x, y in HAND_STREAMS[name]:
        assert ref.add(t, x, y) == kf.update((x, y), t)[0]
        assert np.allclose(ref.x, kf.x, atol=1e-12) and np.allclose(ref.P, kf.P, atol=1e-12)
        for now in (t, t + 0.25, t + 0.49, t + 0.51):
            assert ref.valid(now) == real_valid(kf, now, p), (name, t, now)


def walk(t):
    return 0.5 + 0.08 * t, -0.2 + 0.05 * t


# events: ("det", scan stamp) arrives now, or ("snap", now); frames arrive late (latency 0.3 s)
SNAP_EVENTS = (
    [("det", round(0.1 * k, 3)) for k in range(4)]
    + [("snap", 0.6), ("snap", 0.9)]  # 0.9 - 0.3 > 0.5: the snapshot drops the track
    + [("det", 0.7), ("snap", 1.0)]   # captured at 0.7 (0.4 s after the last update), arrives at 1.0: new track
    + [x for k in range(8, 15) for x in (("det", round(0.1 * k, 3)), ("snap", round(0.1 * k + 0.3, 3)))]
)


def test_reference_matches_the_real_tracker_with_snapshot_pruning():
    """Tracker.update + Tracker.snapshot of the fixture (one person) against add + velocity."""
    p = real.TrackParams()
    tr, ref = real.Tracker(p), pv.PersonVelocityTracker()
    seen_valid = 0
    for ev, t in SNAP_EVENTS:
        if ev == "det":
            tr.update(t, [("person", *walk(t))])
            ref.add(t, *walk(t))
            continue
        out = tr.snapshot(t)
        vx, vy, ok = ref.velocity(t)
        real_ok = bool(out) and out[0]["valid"]
        assert len(out) <= 1 and ok == real_ok, t
        if ok:
            seen_valid += 1
            assert vx == pytest.approx(out[0]["vx"], abs=1e-12) and vy == pytest.approx(out[0]["vy"], abs=1e-12)
    assert seen_valid >= 2
    assert ref.start == pytest.approx(0.7)  # restarted at the late frame, as the real node


def test_torch_twin_drops_a_track_at_snapshot_like_the_reference():
    b = pvt.PersonVelocityBatch(1, DT, 9, "cpu")
    ref = pv.PersonVelocityTracker()
    yaw = torch.zeros(1)
    for k in range(7):
        b.record_pose(torch.tensor([k]), torch.zeros(1, 2), yaw)
    for k in range(7):
        x, y = walk(k * DT)
        b.received(torch.tensor([True]), torch.tensor([k + 6]))
        b.add(torch.tensor([True]), torch.tensor([k]), torch.tensor([math.hypot(x, y)]), torch.tensor([math.atan2(y, x)]))
        ref.add(k * DT, *pv.detection_point(0, 0, 0, math.hypot(x, y), math.atan2(y, x)))
    now = torch.tensor([6 + 11])  # 0.55 s after the last update
    b.received(torch.tensor([True]), now)
    _, _, ok = b.velocity(now, now)
    assert not bool(ok[0]) and not bool(b.has[0])
    assert ref.velocity(17 * DT)[2] is False and ref.x is None


def test_outlier_is_rejected_and_a_long_gap_restarts():
    tr = pv.PersonVelocityTracker()
    for t, x, y in HAND_STREAMS["outlier"][:6]:
        tr.add(t, x, y)
    assert tr.add(0.6, 1.5, -1.0) == "REJECT" and tr.samples == 6
    assert tr.add(1.2, 0.0, 0.0) == "RESET" and tr.samples == 1


def test_validity_needs_samples_duration_age_and_alive():
    tr = pv.PersonVelocityTracker()
    for k in range(4):
        tr.add(0.1 * k, 0.01 * k, 0.0)
    assert not tr.valid(0.3)  # 4 samples
    tr.add(0.4, 0.04, 0.0)
    assert tr.valid(0.4) and tr.valid(0.4 + pv.MAX_AGE_S)
    assert not tr.valid(0.4 + pv.MAX_AGE_S + 0.05)
    assert not tr.valid(0.4, alive=False)
    short = pv.PersonVelocityTracker()
    for k in range(6):
        short.add(0.05 * k, 0.0, 0.0)  # 6 samples over 0.25 s < 0.3 s
    assert not short.valid(0.25)
    assert short.velocity(0.25) == (0.0, 0.0, False)


def test_walking_person_converges_to_its_velocity_in_the_heading_frame():
    tr = pv.PersonVelocityTracker()
    for k in range(40):
        tr.add(0.1 * k, 1.0, -0.3 + 0.1 * 0.1 * k)  # +y at 0.1 m/s
    f, l_, ok = tr.heading_velocity(3.9, 0.0)
    assert ok and abs(f) < 1e-6 and l_ == pytest.approx(0.1, abs=1e-3)
    f, l_, ok = tr.heading_velocity(3.9, math.pi / 2)  # robot facing +y: the person walks ahead
    assert ok and f == pytest.approx(0.1, abs=1e-3) and abs(l_) < 1e-6


# ---- torch twin equals the reference ----
def run_streams(n_env=24, steps=400, seed=3):
    """Random detection streams with gaps, outliers, misses and resets; compare every step."""
    rng = random.Random(seed)
    slots = 9
    batch = pvt.PersonVelocityBatch(n_env, DT, slots, "cpu")
    refs = [pv.PersonVelocityTracker() for _ in range(n_env)]
    recv = [-1] * n_env
    ep = [0] * n_env
    delay = [rng.randint(2, 8) for _ in range(n_env)]
    poses = [dict() for _ in range(n_env)]
    person = [[rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15)]
              for _ in range(n_env)]
    robot = [[0.0, 0.0, rng.uniform(-3, 3)] for _ in range(n_env)]
    worst, valid_seen, rejects = 0.0, 0, 0
    for _ in range(steps):
        resets = [i for i in range(n_env) if rng.random() < 0.01]
        for i in resets:
            ep[i], recv[i], poses[i] = 0, -1, {}
            refs[i].reset()
        if resets:
            batch.reset(torch.tensor(resets))
        got, mask, src, dist, bear = [], [], [], [], []
        for i in range(n_env):
            r = robot[i]
            r[0] += 0.1 * math.cos(r[2]) * DT
            r[1] += 0.1 * math.sin(r[2]) * DT
            r[2] += rng.uniform(-0.1, 0.1)
            poses[i][ep[i]] = tuple(r)
            p = person[i]
            p[0] += p[2] * DT
            p[1] += p[3] * DT
            s = ep[i] - delay[i]
            g = s >= 0 and rng.random() < (0.5 if rng.random() < 0.9 else 0.0)  # bursts of silence
            det = g and rng.random() < 0.8
            if det:
                rx, ry, ryaw = poses[i][s]
                px, py = p[0] + rng.gauss(0, 0.02), p[1] + rng.gauss(0, 0.02)
                if rng.random() < 0.05:
                    px, py = px + 1.5, py - 1.0  # outlier (misclassified cart)
                d = math.hypot(px - rx, py - ry)
                b = math.atan2(py - ry, px - rx) - ryaw
            else:
                s, d, b = 0, 0.0, 0.0
            got.append(g)
            mask.append(det)
            src.append(s)
            dist.append(d)
            bear.append(b)
        step_t = torch.tensor(ep)
        xy = torch.tensor([[r[0], r[1]] for r in robot], dtype=torch.float64)
        yaw = torch.tensor([r[2] for r in robot], dtype=torch.float64)
        batch.record_pose(step_t, xy, yaw)
        batch.received(torch.tensor(got), step_t)
        batch.add(torch.tensor(mask), torch.tensor(src), torch.tensor(dist, dtype=torch.float64),
                  torch.tensor(bear, dtype=torch.float64))
        now_t = step_t  # synced clocks: now = the current step (ce0122630)
        f, l_, ok = batch.heading_velocity(now_t, step_t, yaw)
        for i in range(n_env):
            if got[i]:
                recv[i] = ep[i]
            if mask[i]:
                rx, ry, ryaw = poses[i][src[i]]
                rejects += refs[i].add(src[i] * DT, *pv.detection_point(rx, ry, ryaw, dist[i], bear[i])) == "REJECT"
            alive = recv[i] >= 0 and (ep[i] - recv[i]) * DT <= pv.MAX_AGE_S + pv.EPS_S
            rf, rl, rok = refs[i].heading_velocity(ep[i] * DT, robot[i][2], alive)
            assert bool(ok[i]) == rok, (i, ep[i])
            worst = max(worst, abs(float(f[i]) - rf), abs(float(l_[i]) - rl))
            valid_seen += rok
            ep[i] += 1
    return worst, valid_seen, rejects


def test_torch_twin_gives_the_reference_numbers():
    worst, valid_seen, rejects = run_streams()
    assert valid_seen > 1000 and rejects > 20  # many valid estimates and gate rejections covered
    assert worst < 1e-9


def test_tracker_uses_no_random_numbers():
    state = torch.get_rng_state()
    py_state = random.getstate()
    b = pvt.PersonVelocityBatch(4, DT, 9, "cpu")
    z = torch.zeros(4, dtype=torch.long)
    b.record_pose(z, torch.zeros(4, 2), torch.zeros(4))
    b.received(torch.ones(4, dtype=torch.bool), z)
    b.add(torch.ones(4, dtype=torch.bool), z, torch.ones(4), torch.zeros(4))
    b.heading_velocity(z, z, torch.zeros(4))
    assert torch.equal(torch.get_rng_state(), state)
    assert random.getstate() == py_state


# ---- with the vision noise model ----
def through_vision(n, dist0, speed, seed=11, steps=None, delay_steps=None):
    """Robot standing at the origin facing +x; a person (radius 0.04) crosses dist0 ahead to the left at
    speed. Returns (valid share, left estimates, forward estimates) from step 30 on. delay_steps fixes the
    vision latency of every env (else drawn per env, 2-8 steps)."""
    steps = steps or int(0.5 * dist0 / speed / DT)
    vm = vsim.VisionModel(n, 1, DT, "cpu", seed=seed)
    vm.reset(torch.arange(n))
    if delay_steps is not None:
        vm.delay_steps[:] = delay_steps
    batch = pvt.PersonVelocityBatch(n, DT, vm.slots, "cpu")
    xy, yaw = torch.zeros(n, 2), torch.zeros(n)
    left, fwd, valid = [], [], []
    for k in range(steps):
        py = -0.25 * dist0 + speed * k * DT
        ep = torch.full((n,), k)
        d = torch.full((n, 1), math.hypot(dist0, py) - 0.04)
        br = torch.full((n, 1), math.atan2(py, dist0))
        vis = (br.abs() < math.radians(29)) & (d < 1.5)
        vm.step(ep, d, br, vis, torch.zeros(n, 1, dtype=torch.long))
        batch.record_pose(ep, xy, yaw)
        batch.received(vm.last_got, ep)
        batch.add(vm.last_det & (vm.kind == vsim.PERSON), vm.stamp_step, vm.dist, vm.bearing)
        f, l_, ok = batch.heading_velocity(ep, ep, yaw)
        if k >= 30:
            left.append(l_[ok])
            fwd.append(f[ok])
            valid.append(ok.double().mean())
    return float(torch.stack(valid).mean()), torch.cat(left), torch.cat(fwd)


def test_velocity_from_the_vision_model_follows_a_crossing_person():
    share, left, _ = through_vision(256, 1.0, 0.1)
    assert share > 0.8
    assert abs(float(left.mean()) - 0.1) < 0.02
    assert float(left.std()) < 0.06


def test_last_got_and_last_det_mark_the_received_frames():
    vm = vsim.VisionModel(8, 1, DT, "cpu", seed=2)
    vm.reset(torch.arange(8))
    stamps = vm.stamp_step.clone()
    for k in range(40):
        vm.step(torch.full((8,), k), torch.full((8, 1), 0.5), torch.zeros(8, 1), torch.ones(8, 1, dtype=torch.bool),
                torch.zeros(8, 1, dtype=torch.long))
        changed = vm.stamp_step != stamps
        assert torch.equal(changed, changed & vm.last_det)
        assert torch.equal(vm.last_det, vm.last_det & vm.last_got)
        stamps = vm.stamp_step.clone()


# ---- observation layout and mirror ----
SPEC_PV = dataclasses.replace(ts.SPEC, **RECIPE, vision_obs=1, person_vel_obs=1)


def test_layout_puts_three_cells_after_vision():
    base = dataclasses.replace(ts.SPEC, **RECIPE, vision_obs=1)
    assert ts.obs_dim(SPEC_PV) == ts.obs_dim(base) + 3 == 127
    names = ts.obs_names(SPEC_PV)
    assert names[-11:-3] == list(ts.VISION_NAMES)
    assert names[-3:] == ["person_vfwd", "person_vleft", "person_vvalid"]
    assert ts.obs_blocks(SPEC_PV)[-2:] == ["vision", "person_vel"]


def test_switch_needs_vision_and_defaults_off():
    assert ts.SPEC.person_vel_obs == 0
    with pytest.raises(ValueError, match="needs vision_obs"):
        ts.make_spec({"person_vel_obs": 1})
    assert ts.make_spec({"vision_obs": 1, "person_vel_obs": 1}).person_vel_obs == 1


def test_block_scales_clamps_and_zeroes_when_invalid():
    out = ts.person_vel_block(torch.tensor([0.1, -0.5, 0.1]), torch.tensor([-0.04, 0.3, 0.1]),
                              torch.tensor([True, True, False]))
    assert torch.allclose(out, torch.tensor([[0.5, -0.2, 1.0], [-1.0, 1.0, 1.0], [0.0, 0.0, 0.0]]))


def test_build_observation_places_the_block_last():
    n = 2
    vel = ts.person_vel_block(torch.tensor([0.1, 0.0]), torch.tensor([0.05, 0.0]), torch.tensor([True, False]))
    obs = ts.build_observation(torch.ones(n, 360), torch.ones(n), torch.zeros(n), torch.zeros(n, 2), SPEC_PV,
                               person_vel=vel)
    assert obs.shape == (n, 127)
    assert torch.equal(obs[:, -3:], vel)
    zero = ts.build_observation(torch.ones(n, 360), torch.ones(n), torch.zeros(n), torch.zeros(n, 2), SPEC_PV)
    assert torch.equal(zero[:, -3:], torch.zeros(n, 3))


def test_mirror_flips_only_the_left_velocity():
    perm, sign = sym.mirror_table(SPEC_PV)
    names = ts.obs_names(SPEC_PV)
    for nm in ts.PERSON_VEL_NAMES:
        i = names.index(nm)
        assert perm[i] == i
        assert sign[i] == (-1.0 if nm == "person_vleft" else 1.0)
    i = names.index("vision_sin")
    assert sign[i] == -1.0


# ---- widening: 8 vision + 3 velocity cells, new weights zero ----
def check_keeps_outputs(ck, spec0):
    spec = dataclasses.replace(spec0, vision_obs=1, person_vel_obs=1)
    new = wc.add_vision(ck, spec)
    at, a_dim = ts.obs_dim(spec0), ts.obs_dim(spec)
    n_priv = ck["critic_state_dict"]["mlp.0.weight"].shape[1] - at
    assert a_dim - at == 11
    for key in ("actor_state_dict", "critic_state_dict"):
        sd = new[key]
        assert torch.equal(sd["mlp.0.weight"][:, at:a_dim], torch.zeros_like(sd["mlp.0.weight"][:, at:a_dim]))
        assert torch.equal(sd["obs_normalizer._mean"][0, at:a_dim], torch.zeros(11))
        assert torch.equal(sd["obs_normalizer._var"][0, at:a_dim], torch.ones(11))
    g = torch.Generator().manual_seed(4)
    x = torch.rand(1024, a_dim + n_priv, generator=g, dtype=torch.float64) * 4 - 2
    keep = torch.cat((torch.arange(at), torch.arange(a_dim, a_dim + n_priv)))
    old_a = forward(ck["actor_state_dict"], x[:, :at])
    assert torch.equal(forward(new["actor_state_dict"], x[:, :a_dim]), old_a)
    assert torch.equal(forward(new["critic_state_dict"], x), forward(ck["critic_state_dict"], x[:, keep]))
    y = x.clone()
    y[:, at:a_dim] = 5.0
    assert torch.equal(forward(new["actor_state_dict"], y[:, :a_dim]), old_a)
    return new


def test_add_vision_with_velocity_keeps_the_outputs():
    check_keeps_outputs(*trained_recipe_checkpoint())


@pytest.mark.skipif(not os.path.exists(DEMOHISTSYM), reason="demohistsym checkpoint not in this tree")
def test_add_vision_with_velocity_to_demohistsym():
    ck = torch.load(DEMOHISTSYM, map_location="cpu", weights_only=False)
    spec0 = dataclasses.replace(ts.SPEC, **RECIPE)
    new = check_keeps_outputs(ck, spec0)
    assert new["actor_state_dict"]["mlp.0.weight"].shape[1] == 127
    assert new["critic_state_dict"]["mlp.0.weight"].shape[1] == 127 + 20


def test_the_command_line_adds_vision_and_velocity(tmp_path):
    ck, _ = trained_recipe_checkpoint()
    src, out = tmp_path / "in.pt", tmp_path / "out.pt"
    torch.save(ck, src)
    sets = ["prev_action_obs=1", "lidar_frames=3", "speed_cap_obs=1", "speed_cap_range=0.08,0.16",
            "critic_privileged=1", "vision_obs=1", "person_vel_obs=1"]
    args = [sys.executable, os.path.join(HERE, "widen_checkpoint.py"), str(src), str(out), "--add_vision"]
    for s in sets:
        args += ["--set", s]
    subprocess.run(args, check=True, capture_output=True)
    new = torch.load(out, map_location="cpu", weights_only=False)
    assert new["actor_state_dict"]["mlp.0.weight"].shape[1] == 127
    assert new["widened_spec"]["person_vel_obs"] == 1


def test_export_rule_matches_the_module():
    pytest.importorskip("onnx")
    pytest.importorskip("onnxruntime")
    import export_policy as ep

    assert ep.PERSON_VEL_RULE == {
        "method": "cv_kalman",
        "source": "feat/agent-recovery-person-tracks ce0122630 pode_vision tracks.py, track_node.py",
        "measurement_std": pv.MEAS_STD,
        "accel_std": pv.ACCEL_STD,
        "initial_velocity_std": pv.INIT_VEL_STD,
        "max_age_s": pv.MAX_AGE_S,
        "reset_gap_s": pv.RESET_GAP_S,
        "min_samples": pv.MIN_SAMPLES,
        "min_duration_s": pv.MIN_DURATION_S,
        "gate": pv.GATE,
    }
    assert ep.block_entries(SPEC_PV)["person_vel"]["names"] == list(ts.PERSON_VEL_NAMES)
    obs = ep.inference_obs(__import__("numpy").random.default_rng(0), 16, SPEC_PV)
    assert obs.shape == (16, 127)
