"""merge_pace._send_pace: 속도 상한은 로봇이 3 s 동안만 붙들고 있으므로 켜 있는 동안 1 s마다 다시 보내고, 풀 때는 바로 한 번 보낸다."""
from __future__ import annotations

from types import SimpleNamespace

import pytest
from fleet_core.common.commands import EventOut, PaceCmd
from fleet_core.traffic.zone.merge_pace import MergePace


class Sender(MergePace):
    def __init__(self):
        self._out = []

    def _event(self, level, code, detail, robot=""):
        self._out.append(EventOut(level, code, detail, robot))

    def paced(self):
        return [(c.order_id, c.speed_mps) for c in self._out if isinstance(c, PaceCmd)]


@pytest.fixture
def s():
    return Sender()


def robot(order="o1", goal=7):
    return SimpleNamespace(name="pode1", dest="WORK", pace=None,
                           move_order=SimpleNamespace(id=order) if order else None,
                           goal=SimpleNamespace(id=goal) if goal else None)


def test_an_unchanged_limit_is_sent_again_every_second(s):
    m = robot()
    for k in range(31):  # 0.0 ~ 3.0 s, 10 Hz
        s._send_pace(m, 0.07, round(100.0 + k * 0.1, 6))
    assert s.paced() == [("o1", 0.07)] * 4
    assert [e.code for e in s._out if isinstance(e, EventOut)] == ["MERGE_SLOWDOWN"]


def test_a_new_value_waits_for_the_next_send(s):
    m = robot()
    s._send_pace(m, 0.07, 0.0)
    s._send_pace(m, 0.09, 0.5)
    assert s.paced() == [("o1", 0.07)]
    s._send_pace(m, 0.09, 1.0)
    assert s.paced() == [("o1", 0.07), ("o1", 0.09)]


def test_a_tiny_change_repeats_the_old_value(s):
    m = robot()
    s._send_pace(m, 0.07, 0.0)
    s._send_pace(m, 0.075, 1.0)
    assert s.paced() == [("o1", 0.07)] * 2


def test_a_release_goes_out_at_once_and_only_once(s):
    m = robot()
    s._send_pace(m, 0.07, 0.0)
    for k in range(1, 40):
        s._send_pace(m, 0.0, k * 0.1)
    assert s.paced() == [("o1", 0.07), ("o1", 0.0)]


def test_no_limit_means_no_message(s):
    m = robot()
    for k in range(40):
        s._send_pace(m, 0.0, k * 0.1)
    assert s._out == []


def test_a_new_order_starts_without_the_old_limit(s):
    m = robot()
    s._send_pace(m, 0.07, 0.0)
    m.move_order.id = "o2"
    s._send_pace(m, 0.0, 0.1)
    assert s.paced() == [("o1", 0.07)]  # 앞 주문의 상한은 로봇이 주문과 함께 버린다
    s._send_pace(m, 0.08, 0.2)
    assert s.paced()[-1] == ("o2", 0.08)
