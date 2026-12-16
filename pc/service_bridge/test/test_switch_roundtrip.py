# ---- 왕복 시험 도구(S7)의 순수 판정: DB · ROS 없이 ----
from __future__ import annotations

from service_bridge.tools import switch_roundtrip as sr


def test_syncing_after_since_counts():
    assert sr.saw_syncing([(1.0, "RUNNING"), (5.0, "SYNCING"), (6.0, "RUNNING")], since=4.0)


def test_syncing_before_since_is_a_miss():
    assert not sr.saw_syncing([(1.0, "SYNCING"), (5.0, "RUNNING")], since=4.0)


def test_no_events_is_a_miss():
    assert not sr.saw_syncing([], since=0.0)


def test_syncing_at_since_counts():
    assert sr.saw_syncing([(4.0, "SYNCING")], since=4.0)


def test_switch_idle():
    assert sr.switch_idle({"work_state": {"switch": None}})
    assert not sr.switch_idle({"work_state": {"switch": {"phase": "WAITING"}}})
    assert not sr.switch_idle(None)
    assert not sr.switch_idle({"work_state": {}})


def test_directions_alternate_starting_with_test():
    assert sr.directions(2) == ["TEST", "NORMAL", "TEST", "NORMAL"]
