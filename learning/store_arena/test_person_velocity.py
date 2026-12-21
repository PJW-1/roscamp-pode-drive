"""Person velocity block: the reference rule, its torch twin, the observation layout, mirror and widening.
Run: python -m pytest learning/store_arena/test_person_velocity.py -q (no Isaac)."""

import dataclasses
import math
import os
import random
import subprocess
import sys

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


# ---- reference rule ----
def test_constant_velocity_seen_from_a_moving_turning_robot():
    tr = pv.PersonVelocityTracker()
    vx, vy = 0.08, -0.05
    for k in range(20):
        t = k * DT
        rx, ry, ryaw = 0.3 + 0.1 * t, -0.2 + 0.05 * t, 0.4 + 0.8 * t
        px, py = 1.0 + vx * t, 0.5 + vy * t
        d = math.hypot(px - rx, py - ry)
        b = math.atan2(py - ry, px - rx) - ryaw
        x, y = pv.detection_point(rx, ry, ryaw, d, b)
        tr.add(t, x, y)
    ex, ey, ok = tr.velocity(19 * DT)
    assert ok
    assert ex == pytest.approx(vx, abs=1e-9) and ey == pytest.approx(vy, abs=1e-9)
    yaw = 1.2
    f, l_, ok = tr.heading_velocity(19 * DT, yaw)
    assert ok
    assert f == pytest.approx(math.cos(yaw) * vx + math.sin(yaw) * vy, abs=1e-9)
    assert l_ == pytest.approx(-math.sin(yaw) * vx + math.cos(yaw) * vy, abs=1e-9)


def test_person_walking_left_across_a_robot_facing_east_reads_left_positive():
    tr = pv.PersonVelocityTracker()
    for k in range(10):
        tr.add(k * 0.1, 1.0, -0.3 + 0.1 * k * 0.1)  # moving +y at 0.1 m/s
    f, l_, ok = tr.heading_velocity(0.9, 0.0)
    assert ok and f == pytest.approx(0.0, abs=1e-9) and l_ == pytest.approx(0.1, abs=1e-9)


def test_validity_needs_count_span_and_a_recent_detection():
    tr = pv.PersonVelocityTracker()
    for k in range(3):
        tr.add(k * 0.2, 0.01 * k, 0.0)
    assert not tr.velocity(0.4)[2]  # 3 < MIN_DETS
    tr.add(0.6, 0.03, 0.0)
    assert tr.velocity(0.6)[2]
    assert tr.velocity(0.6 + pv.MAX_AGE_S)[2]  # age == limit: still valid
    assert not tr.velocity(0.6 + pv.MAX_AGE_S + 0.05)[2]
    short = pv.PersonVelocityTracker()
    for k in range(6):
        short.add(k * 0.05, 0.0, 0.0)  # 6 points over 0.25 s < MIN_SPAN_S
    assert not short.velocity(0.25)[2]
    assert short.velocity(0.25)[:2] == (0.0, 0.0)


def test_window_drops_old_points():
    tr = pv.PersonVelocityTracker()
    for k in range(40):  # 2 s at 20 Hz, velocity changes at 1 s
        t = k * DT
        x = 0.1 * min(t, 0.9)  # walks, then stands from 0.9 s
        tr.add(t, x, 0.0)
    assert len(tr.pts) == round(pv.WINDOW_S / DT) + 1
    vx, _, ok = tr.velocity(39 * DT)
    assert ok and vx == pytest.approx(0.0, abs=1e-9)  # only the standing second


def test_gate_ignores_a_far_detection_while_the_track_is_fresh_and_restarts_when_stale():
    tr = pv.PersonVelocityTracker()
    for k in range(6):
        tr.add(k * 0.1, 0.01 * k, 0.0)
    tr.add(0.6, 1.0, 1.0)  # one misclassified cart far away: ignored
    assert tr.pts[-1] == (0.5, pytest.approx(0.05), 0.0)
    tr.add(0.5 + pv.MAX_AGE_S + 0.1, 1.0, 1.0)  # after the track went stale: new track
    assert tr.pts == [(pytest.approx(1.1), 1.0, 1.0)]
    near = pv.PersonVelocityTracker()
    near.add(0.0, 0.0, 0.0)
    near.add(1.0, pv.GATE_M + pv.GATE_SPEED_MPS * 1.0 - 1e-6, 0.0)  # inside the gate after 1 s
    assert len(near.pts) == 2  # joined; the first point is exactly WINDOW_S old and stays


# ---- torch twin equals the reference ----
def run_streams(n_env=24, steps=400, seed=3):
    """Random detection streams with gaps, outliers, misses and resets; compare every step."""
    rng = random.Random(seed)
    slots = 9
    batch = pvt.PersonVelocityBatch(n_env, DT, slots, "cpu")
    refs = [pv.PersonVelocityTracker() for _ in range(n_env)]
    ep = [0] * n_env
    delay = [rng.randint(2, 8) for _ in range(n_env)]
    poses = [dict() for _ in range(n_env)]  # step -> pose
    person = [[rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15)]
              for _ in range(n_env)]
    robot = [[0.0, 0.0, rng.uniform(-3, 3)] for _ in range(n_env)]
    worst = 0.0
    valid_seen = 0
    for _ in range(steps):
        resets = [i for i in range(n_env) if rng.random() < 0.01]
        for i in resets:
            ep[i] = 0
            refs[i].reset()
            poses[i] = {}
        if resets:
            batch.reset(torch.tensor(resets))
        mask, src, dist, bear = [], [], [], []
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
            det = s >= 0 and rng.random() < 0.6
            if det:
                rx, ry, ryaw = poses[i][s]
                px, py = p[0] + rng.gauss(0, 0.01), p[1] + rng.gauss(0, 0.01)
                if rng.random() < 0.05:
                    px, py = px + 1.5, py - 1.0  # outlier (misclassified cart)
                d = math.hypot(px - rx, py - ry)
                b = math.atan2(py - ry, px - rx) - ryaw
            else:
                s, d, b = 0, 0.0, 0.0
            mask.append(det)
            src.append(s)
            dist.append(d)
            bear.append(b)
        step_t = torch.tensor(ep)
        xy = torch.tensor([[r[0], r[1]] for r in robot], dtype=torch.float64)
        yaw = torch.tensor([r[2] for r in robot], dtype=torch.float64)
        batch.record_pose(step_t, xy, yaw)
        batch.add(torch.tensor(mask), torch.tensor(src), torch.tensor(dist, dtype=torch.float64),
                  torch.tensor(bear, dtype=torch.float64))
        f, l_, ok = batch.heading_velocity(step_t, yaw)
        for i in range(n_env):
            if mask[i]:
                rx, ry, ryaw = poses[i][src[i]]
                refs[i].add(src[i] * DT, *pv.detection_point(rx, ry, ryaw, dist[i], bear[i]))
            rf, rl, rok = refs[i].heading_velocity(ep[i] * DT, robot[i][2])
            assert bool(ok[i]) == rok, (i, ep[i])
            worst = max(worst, abs(float(f[i]) - rf), abs(float(l_[i]) - rl))
            valid_seen += rok
            ep[i] += 1
    return worst, valid_seen


def test_torch_twin_gives_the_reference_numbers():
    worst, valid_seen = run_streams()
    assert valid_seen > 1000  # the comparison covered many valid estimates
    assert worst < 1e-9


def test_tracker_uses_no_random_numbers():
    state = torch.get_rng_state()
    py_state = random.getstate()
    b = pvt.PersonVelocityBatch(4, DT, 9, "cpu")
    b.record_pose(torch.zeros(4, dtype=torch.long), torch.zeros(4, 2), torch.zeros(4))
    b.add(torch.ones(4, dtype=torch.bool), torch.zeros(4, dtype=torch.long), torch.ones(4), torch.zeros(4))
    b.heading_velocity(torch.zeros(4, dtype=torch.long), torch.zeros(4))
    assert torch.equal(torch.get_rng_state(), state)
    assert random.getstate() == py_state


# ---- with the vision noise model ----
def test_velocity_from_the_vision_model_follows_a_crossing_person():
    """A person crosses 1 m ahead of a standing robot at 0.1 m/s (left +). The vision model adds delay,
    misses, misclassification and noise; the estimate should still read about +0.1 m/s left."""
    n, steps = 256, 160
    vm = vsim.VisionModel(n, 1, DT, "cpu", seed=11)
    vm.reset(torch.arange(n))
    batch = pvt.PersonVelocityBatch(n, DT, vm.slots, "cpu")
    gen_before = vm.gen.get_state()
    left, valid = [], []
    xy, yaw = torch.zeros(n, 2), torch.zeros(n)
    for k in range(steps):
        t = k * DT
        py = -0.3 + 0.1 * t
        ep = torch.full((n,), k)
        dist = torch.full((n, 1), math.hypot(1.0, py) - 0.04)
        bearing = torch.full((n, 1), math.atan2(py, 1.0))
        vis = (bearing.abs() < math.radians(29)) & (dist < 1.5)
        has, kind, d, b, age = vm.step(ep, dist, bearing, vis, torch.zeros(n, 1, dtype=torch.long))
        batch.record_pose(ep, xy, yaw)
        batch.add(vm.last_det & (vm.kind == vsim.PERSON), vm.stamp_step, vm.dist, vm.bearing)
        f, l_, ok = batch.heading_velocity(ep, yaw)
        if k >= 60:
            left.append(l_[ok])
            valid.append(ok.float().mean())
    assert not torch.equal(vm.gen.get_state(), gen_before)  # the model did draw numbers
    est = torch.cat(left)
    assert float(torch.stack(valid).mean()) > 0.8
    assert abs(float(est.mean()) - 0.1) < 0.01
    assert float(est.std()) < 0.06


def test_last_det_marks_the_steps_that_received_a_detection():
    vm = vsim.VisionModel(8, 1, DT, "cpu", seed=2)
    vm.reset(torch.arange(8))
    stamps = vm.stamp_step.clone()
    for k in range(40):
        vm.step(torch.full((8,), k), torch.full((8, 1), 0.5), torch.zeros(8, 1), torch.ones(8, 1, dtype=torch.bool),
                torch.zeros(8, 1, dtype=torch.long))
        changed = vm.stamp_step != stamps
        assert torch.equal(changed, changed & vm.last_det)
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
        "window_s": pv.WINDOW_S,
        "min_dets": pv.MIN_DETS,
        "min_span_s": pv.MIN_SPAN_S,
        "max_age_s": pv.MAX_AGE_S,
        "gate_m": pv.GATE_M,
        "gate_speed_mps": pv.GATE_SPEED_MPS,
    }
    assert ep.block_entries(SPEC_PV)["person_vel"]["names"] == list(ts.PERSON_VEL_NAMES)
    obs = ep.inference_obs(__import__("numpy").random.default_rng(0), 16, SPEC_PV)
    assert obs.shape == (16, 127)
