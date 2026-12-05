"""zone_locks 끔(기준선 비교 실험 전용): 관제가 잠금 없는 허락 기록을 쓰고, 켬이 기본이다."""
from dataclasses import replace

import pytest
from fleet_core.common.params import load_params
from zone_harness import Harness


def test_the_traffic_layer_uses_locks_unless_told_otherwise():
    assert Harness().traffic.grants._locks is True
    off = Harness(params=replace(load_params(), zone_locks=False))
    assert off.traffic.grants._locks is False


@pytest.mark.parametrize("locks", [True, False])
def test_the_lane_direction_policy_is_asked_only_with_locks(locks):
    """작업 도크에서 출고 도크로 급행(EXPRESS, 차선)을 달린다. 끄면 방향 정책을 묻지 않는다."""
    world = Harness(params=replace(load_params(), zone_locks=locks))
    asked = []
    policy = world.traffic.lanes.refusal
    world.traffic.lanes.refusal = lambda robot, lane, *a: asked.append(lane) or policy(
        robot, lane, *a)
    world.step()
    call = world.call("WORK")
    assert world.run_until(lambda: world.result_of(call) is not None)
    out = world.call("OUTBOUND", "pode2")
    assert world.run_until(lambda: world.result_of(out) is not None)
    assert world.result_of(out).success
    assert ("EXPRESS" in asked) is locks
