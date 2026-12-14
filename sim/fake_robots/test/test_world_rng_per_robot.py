"""rng_per_robot: 로봇마다 난수를 따로 쓰면, 한 로봇의 뽑기가 다른 로봇의 흔들림을 바꾸지 않는다.

기본(끔)은 지금처럼 난수 하나를 네 대가 같이 쓴다. 켜면 걸음 · goal 끝 보고 · 위치 표본이
그 로봇의 난수(seed-로봇 이름)를 쓴다. 청소 로봇 판단만 바꾼 두 칸을 운반 로봇 흔들림을 맞춰 비교할 때 쓴다.
"""
from __future__ import annotations

import random

from fake_robots.world.world import ZoneWorld

ROBOTS = {"pode1": "P-2", "pode2": "P-3", "pode3": "P-1"}
CLEANER = "pode3"


def _world(per_robot: bool, **kw) -> ZoneWorld:
    return ZoneWorld(layout="v7", seed=7, robots=ROBOTS, cleaners=(CLEANER,),
                     overrides={"clean_route_legs": True}, rng_per_robot=per_robot, **kw)


def _poses(w, until_s: float) -> dict:
    while w.t < until_s:
        w.step()
    return {n: (round(r.x, 6), round(r.y, 6)) for n, r in w.robots.items() if n != CLEANER}


def _stir_cleaner(w) -> None:
    """청소 로봇 쪽 뽑기만 미리 바꿔 둔다(청소 로봇 행동이 달라진 것과 같은 효과)."""
    if w._robot_rngs is None:
        w.rng = random.Random("other")
    else:
        w._robot_rngs[CLEANER] = random.Random("other")


def test_default_shares_one_rng():
    w = _world(False)
    assert w._robot_rngs is None


def test_per_robot_rng_keeps_transport_noise_when_the_cleaner_draws_differ():
    a, b = _world(True), _world(True)
    _stir_cleaner(b)
    assert _poses(a, 8.0) == _poses(b, 8.0)
    assert set(a._robot_rngs) >= {"pode1", "pode2"}


def test_shared_rng_changes_transport_noise_when_the_cleaner_draws_differ():
    a, b = _world(False), _world(False)
    _stir_cleaner(b)
    assert _poses(a, 8.0) != _poses(b, 8.0)
