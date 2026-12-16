"""merge_slowdown: 도크가 비는 순간에 맞춰 미리 줄인다(관제 merge_pace.py, 세계는 PaceCmd를 속도 상한으로 쓴다)."""
from __future__ import annotations

import pytest
from fake_robots.world.world import ZoneWorld
from fleet_core.common.commands import PaceCmd
from fleet_core.common.params import load_params

ROBOTS = {"pode1": "P-2", "pode2": "P-3"}


def run(on, seed=3, seconds=None, **extra):
    w = ZoneWorld(layout="v7", seed=seed, robots=dict(ROBOTS), dock_s=26.0, rng_per_robot=True,
                  overrides={"merge_slowdown": on, **extra})
    for _ in range(round((seconds or 900.0) / w.dt)):
        w.step()
        if seconds is None and w.orders_done():
            break
    return w, sum(w.order_metrics.base_waits)


@pytest.fixture(scope="module")
def pair():
    return run(False), run(True)


def test_off_by_default_and_no_command_when_off(pair):
    assert load_params().merge_slowdown is False
    (off, _), _ = pair
    assert not off.commands_of(PaceCmd)


def test_on_the_wait_before_the_docks_gets_shorter_without_a_violation(pair):
    (off, waited), (on, less) = pair
    assert on.orders_done() and off.orders_done()
    assert less < waited - 10.0
    assert not on.violations and on.guard_stops == 0


def test_speeds_stay_between_the_bounds(pair):
    _, (on, _) = pair
    sent = on.commands_of(PaceCmd)
    p = on.params
    assert sent and all(c.speed_mps == 0.0 or p.merge_min_speed_mps <= c.speed_mps < p.nav_speed_mps
                        for c in sent)


def test_a_robot_in_a_dock_zone_is_not_paced():
    w = ZoneWorld(layout="v7", seed=3, robots=dict(ROBOTS), dock_s=26.0, rng_per_robot=True,
                  overrides={"merge_slowdown": True})
    for _ in range(4000):
        before = len(w.commands)
        w.step()
        for _, c in w.commands[before:]:
            if isinstance(c, PaceCmd) and c.speed_mps > 0.0:
                held = w.grants().held_by(c.robot)
                assert all(w.site.zones[z].kind != "dock" for z in held)


def test_the_world_caps_the_speed_until_it_is_cleared():
    w, _ = run(False, seconds=5.0)
    r = w.robots["pode1"]
    full = r.run.sub.speed
    w.send(PaceCmd("pode1", r.run.goal_id, 0.05))
    assert r.run.sub.speed == 0.05
    w.send(PaceCmd("pode1", r.run.goal_id, 0.0))
    assert r.run.sub.speed == full


def test_a_limit_for_another_goal_is_ignored():
    w, _ = run(False, seconds=5.0)
    r = w.robots["pode1"]
    full = r.run.sub.speed
    w.send(PaceCmd("pode1", r.run.goal_id - 1, 0.05))
    assert r.run.sub.speed == full


def test_the_limit_is_scaled_from_the_speed_the_eta_uses():
    w, _ = run(True, seed=904, nav_eta_speed_ratio=0.6)
    sent = [c.speed_mps for c in w.commands_of(PaceCmd) if c.speed_mps > 0.0]
    assert sent and max(sent) <= 0.6 * w.params.nav_speed_mps
