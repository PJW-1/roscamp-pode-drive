"""가짜 Pode 하트비트 감시. ROS 없이 돈다."""
from fake_robots.beat_watch import STALL_GAP_S, BeatWatch

TICK = 0.05


def ticks(watch, start, end):
    t = start
    while t < end + 1e-9:
        watch.tick(t)
        t += TICK
    return t - TICK


def test_lost_after_the_timeout_while_the_node_runs():
    w = BeatWatch(0.5, now=0.0)
    last = ticks(w, 0.0, 0.45)
    assert not w.lost(last)
    last = ticks(w, last + TICK, 0.6)
    assert w.lost(last)


def test_a_beat_resets_it():
    w = BeatWatch(0.5, now=0.0)
    ticks(w, 0.0, 0.4)
    w.beat(0.4)
    last = ticks(w, 0.45, 0.85)
    assert not w.lost(last)


def test_zero_timeout_never_loses():
    w = BeatWatch(0.0, now=0.0)
    assert not w.lost(ticks(w, 0.0, 10.0))


def test_time_the_node_itself_did_not_run_does_not_count():
    # 같은 프로세스가 0.8 s 멈췄다 깨면 보내는 쪽도 멈춰 있었다. 깬 틱에서 끊김이라 하지 않는다
    w = BeatWatch(0.5, now=0.0)
    ticks(w, 0.0, 0.2)
    w.beat(0.2)
    w.tick(0.25)
    w.tick(1.05)
    assert not w.lost(1.05)
    w.beat(1.07)  # 쌓여 있던 하트비트가 들어온다
    assert not w.lost(ticks(w, 1.1, 1.5))


def test_a_real_loss_is_still_found_after_a_stall():
    w = BeatWatch(0.5, now=0.0)
    ticks(w, 0.0, 0.2)
    w.beat(0.2)
    w.tick(0.25)
    w.tick(1.05)  # 0.8 s 멈춤 뒤 하트비트가 더 오지 않는다
    last = ticks(w, 1.1, 1.3)
    assert not w.lost(last), "only 0.25 s of running time since the beat"
    last = ticks(w, last + TICK, 1.6)
    assert w.lost(last)


def test_small_tick_delays_still_count():
    # 틱이 조금씩 늦는 것은 멈춤이 아니다
    w = BeatWatch(0.5, now=0.0)
    t = 0.0
    while t < 0.6:
        w.tick(t)
        t += STALL_GAP_S * 0.9
    assert w.lost(t - STALL_GAP_S * 0.9)
