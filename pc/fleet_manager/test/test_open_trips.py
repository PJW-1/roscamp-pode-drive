"""list_open_trips 부르기(RQ-F1 2 · 3번, ROS 없이). 시계는 now 인자로 넣는다."""
import pytest
from fleet_manager.open_trips import DONE, RETRY, STALE, OpenTripsCall


def new_call():
    # 지연 배수 1.0: 시각 시험이 지터 없이 돈다
    return OpenTripsCall(1.0, 10.0, 3.0, rand=lambda: 0.5)


def test_nothing_is_called_before_hello_gives_an_epoch():
    call = new_call()
    assert call.due(0.0, None, True) is None
    assert call.due(0.0, 7, False) is None, "the server is not there yet"
    assert call.due(0.0, 7, True) is not None


def test_one_call_at_a_time_and_the_epoch_it_carries():
    call = new_call()
    key = call.due(0.0, 7, True)
    assert call.due(0.1, 7, True) is None
    assert call.epoch_of(key) == 7


def test_an_accepted_answer_ends_the_recovery_list():
    call = new_call()
    key = call.due(0.0, 7, True)
    assert call.answer(key, 0.5, True) == DONE
    assert call.done
    assert call.due(100.0, 7, True) is None, "called once per start"


@pytest.mark.parametrize("accepted", [False, None])
def test_a_refusal_or_no_reply_is_called_again_after_1_2_4_8_10_s(accepted):
    call = new_call()
    now = 0.0
    key = call.due(now, 7, True)
    for gap in (1.0, 2.0, 4.0, 8.0, 10.0, 10.0):
        assert call.answer(key, now, accepted) == RETRY
        assert call.due(now + gap - 0.01, 7, True) is None
        now += gap
        key = call.due(now, 7, True)
        assert key is not None
    assert call.answer(key, now, True) == DONE


def test_no_reply_within_3_s_expires_the_call():
    call = new_call()
    key = call.due(0.0, 7, True)
    assert call.expire(2.9) is None
    assert call.expire(3.0) == key
    assert call.due(3.9, 7, True) is None
    assert call.due(4.0, 7, True) is not None


def test_an_answer_to_an_expired_call_is_thrown_away():
    call = new_call()
    old = call.due(0.0, 7, True)
    call.expire(3.0)
    new = call.due(4.0, 7, True)
    assert call.answer(old, 4.5, True) == STALE
    assert not call.done
    assert call.answer(new, 4.6, True) == DONE


def test_jitter_stays_within_20_percent():
    for rand, gap in ((0.0, 0.8), (1.0, 1.2)):
        call = OpenTripsCall(1.0, 10.0, 3.0, rand=lambda r=rand: r)
        key = call.due(0.0, 7, True)
        call.answer(key, 0.0, False)
        assert call.due(gap - 0.01, 7, True) is None
        assert call.due(gap + 1e-9, 7, True) is not None


def test_an_answer_that_comes_after_the_limit_is_thrown_away_even_before_expire():
    call = new_call()
    key = call.due(0.0, 7, True)
    assert call.answer(key, 3.2, True) == STALE
    assert not call.done
    assert call.due(3.2 + 1.0, 7, True) is not None, "called again after the first interval"


def test_a_list_the_core_refused_is_called_again():
    call = new_call()
    key = call.due(0.0, 7, True)
    assert call.answer(key, 0.5, True) == DONE
    call.refused(0.5)
    assert not call.done
    assert call.due(1.49, 7, True) is None
    assert call.due(1.5, 7, True) is not None


def test_the_interval_stays_capped_after_many_failures():
    call = new_call()
    now = 0.0
    for _ in range(1100):
        key = call.due(now, 7, True)
        assert key is not None
        assert call.answer(key, now, False) == RETRY
        now += 10.0 * 1.2 + 0.01  # 상한 10 s에 흔들림 +20 %를 더한 것보다 늦게
    key = call.due(now, 7, True)
    assert call.answer(key, now + 0.5, True) == DONE
