"""people_wait(사람 앞 정지의 기다림 신호) 받기. ROS 없이 돈다."""
import pytest
from pode_fsm.people_wait import PeopleWait


def test_nothing_received_is_not_waiting():
    assert not PeopleWait().active(0.0)


def test_a_fresh_true_is_waiting_and_a_false_ends_it():
    w = PeopleWait(1.0)
    w.see(True, 10.0)
    assert w.active(10.5)
    w.see(False, 10.6)
    assert not w.active(10.6)


def test_a_true_that_is_not_repeated_runs_out():
    w = PeopleWait(1.0)
    w.see(True, 10.0)
    assert w.active(11.0)
    assert not w.active(11.01)


@pytest.mark.parametrize("bad", [0.0, -1.0])
def test_the_timeout_must_be_positive(bad):
    with pytest.raises(ValueError, match="people_wait_timeout_s"):
        PeopleWait(bad)
