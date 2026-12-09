# ---- 줄 복귀(clean_box_rejoin): 줄 위에서 막히면 상자 너머 지점을 로봇 costmap으로 골라 남은 줄을 잇는다 ----
import math
from dataclasses import replace

import pytest
from test_zone_clean_simplify import _blocked, _box, _ev, _east
from test_zone_cleaning import CLEANER_NAME, World

from fleet_core.common.commands import BLOCKED_AT, CLEAR, NO_ANSWER, UNKNOWN, CheckClearCmd
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.cleaning import LINE, LINE_NAV, REJOIN_ANSWER_S


def _rejoin(**kw):
    return _box(clean_box_nav=True, clean_box_rejoin=True, **kw)


def _asks(w):
    return [o for o in w.out if isinstance(o, CheckClearCmd) and o.robot == CLEANER_NAME]


def _answer(w, answer, ask=None):
    ask = ask or _asks(w)[-1]
    w.t.on_clear_check(CLEANER_NAME, ask.check_id, answer)
    w.out += w.t.take_output()


def _blocked_on_line(w, s=0.1, box=0.2):
    """동쪽 줄(0.5 m) s에서 box의 상자로 막힌 상태(몸 틈 밖이라 물러나지 않음)."""
    k, a, b, _ = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, s)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, box), "unknown"))
    w.state[CLEANER_NAME] = "MOVING"
    return k, a, b


def _s_of(a, b, q):
    return ((q[0] - a[0]) * (b[0] - a[0]) + (q[1] - a[1]) * (b[1] - a[1])) / math.dist(a, b)


def _go(w):
    """비었다는 답을 받고 다음 tick에 보낸 복귀 지점 Nav2 다리와 그 MoveCmd."""
    _answer(w, CLEAR)
    w.step()
    leg = w.job.leg
    assert leg is not None and leg.kind == LINE_NAV
    return leg, w.moves("nav_goal")[-1]


# ---- 파라미터와 기본 끔 ----
def test_the_rejoin_keys_are_off_by_default():
    p = load_params()
    assert p.clean_box_rejoin is False and p.clean_box_rejoin_moves == 2


def test_rejoin_moves_must_not_be_negative():
    with pytest.raises(ValueError):
        replace(load_params(), clean_box_rejoin_moves=-1)


def test_with_rejoin_off_a_line_box_is_uncleaned_without_asking():
    w = World(params=_box(clean_box_nav=True))
    k, _, _ = _blocked_on_line(w)
    assert w.job.uncleaned == [k] and not _asks(w)


def test_rejoin_needs_the_nav_goal_leg():
    w = World(params=_box(clean_box_rejoin=True))
    k, _, _ = _blocked_on_line(w)
    assert w.job.uncleaned == [k] and not _asks(w)


# ---- 묻기 ----
def test_a_line_box_asks_the_robot_beyond_it_instead_of_giving_up():
    w = World(params=_rejoin())
    k, a, b = _blocked_on_line(w)
    [ask] = _asks(w)
    assert k not in w.job.uncleaned and k in w.job.rejoined
    assert ask.radius_m == pytest.approx(w.params.check_radius_m)
    assert _s_of(a, b, (ask.x, ask.y)) == pytest.approx(0.2 + w.params.check_radius_m, abs=1e-6)
    assert abs(ask.y - a[1]) < 1e-9  # 줄 위의 점
    sent = len(w.moves())
    for _ in range(5):
        w.step()
    assert len(w.moves()) == sent  # 답을 기다리는 동안 다른 줄로 가지 않는다


@pytest.mark.parametrize("answer", [BLOCKED_AT, UNKNOWN])
def test_a_blocked_or_unknown_answer_asks_one_cell_further(answer):
    w = World(params=_rejoin())
    _, a, b = _blocked_on_line(w)
    first = _asks(w)[-1]
    _answer(w, answer)
    second = _asks(w)[-1]
    assert second.check_id != first.check_id
    step = w.t._clean_plan.grid.res
    assert _s_of(a, b, (second.x, second.y)) - _s_of(a, b, (first.x, first.y)) == pytest.approx(step)


def test_no_answer_leaves_the_rest_uncleaned_from_where_it_stopped():
    w = World(params=_rejoin())
    k, a, b = _blocked_on_line(w)
    _answer(w, NO_ANSWER)
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")
    assert "and the robot did not answer the clear check in time, box at (" in ev.detail
    assert w.job.segs[k][1] == pytest.approx(w.at(a, b, 0.1))
    assert k not in w.job.rejoins


def test_a_silent_robot_counts_as_no_answer_after_the_wait():
    w = World(params=_rejoin())
    k, _, _ = _blocked_on_line(w)
    for _ in range(round(REJOIN_ANSWER_S / 0.1) + 2):
        w.step()
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")
    assert "did not answer the clear check" in ev.detail


def test_no_clear_point_before_the_line_end_is_uncleaned():
    w = World(params=_rejoin())
    k, a, b, _ = _east(w)
    span = math.dist(a, b)
    w.pos[CLEANER_NAME] = w.at(a, b, span - 0.2)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, span - 0.05), "unknown"))
    w.state[CLEANER_NAME] = "MOVING"
    assert not _asks(w)
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")
    assert "and no clear point beyond the box on the line, box at (" in ev.detail


def test_a_late_answer_for_an_old_check_is_ignored():
    w = World(params=_rejoin())
    _blocked_on_line(w)
    first = _asks(w)[-1]
    _answer(w, BLOCKED_AT)
    _answer(w, CLEAR, first)  # 이미 답한 번호
    [r] = w.job.rejoins.values()
    assert not w.events("CLEAN_REJOIN") and r.check == _asks(w)[-1].check_id


# ---- 복귀 ----
def test_a_clear_point_becomes_the_line_start_by_a_nav_goal_then_the_rest_follows():
    w = World(params=_rejoin())
    k, a, b = _blocked_on_line(w)
    ask = _asks(w)[-1]
    leg, cmd = _go(w)
    assert leg.line == k and (cmd.x, cmd.y) == pytest.approx((ask.x, ask.y))
    [skip] = _ev(w, "CLEAN_LINE_SKIPPED", k)
    assert "0.20 m skipped around the box, box at (" in skip.detail
    assert len(_ev(w, "CLEAN_REJOIN", k)) == 1 and not w.job.uncleaned
    w.pos[CLEANER_NAME] = (cmd.x, cmd.y)
    w.finish(cmd.goal_id)
    w.step()
    line = w.job.leg
    assert line.kind == LINE and line.line == k and line.points[-1] == pytest.approx(b)
    assert k not in w.job.rejoins


def test_a_blocked_rejoin_leg_looks_beyond_the_newly_seen_face():
    w = World(params=_rejoin())
    k, a, b = _blocked_on_line(w)
    _, cmd = _go(w)
    seen = w.at(a, b, 0.32)
    w.state[CLEANER_NAME] = "BLOCKED"
    for _ in range(23):
        w.step(obstacle=(*seen, "unknown"))
    w.state[CLEANER_NAME] = "MOVING"
    assert len(_ev(w, "CLEAN_REJOIN_MOVE", k)) == 1
    ask = _asks(w)[-1]
    assert _s_of(a, b, (ask.x, ask.y)) == pytest.approx(0.32 + w.params.check_radius_m, abs=1e-6)
    _answer(w, CLEAR)
    skips = _ev(w, "CLEAN_LINE_SKIPPED", k)
    assert len(skips) == 2 and "0.12 m skipped" in skips[1].detail  # 0.30 → 0.42, 겹치지 않음


def test_a_face_seen_off_the_line_moves_one_cell_only():
    w = World(params=_rejoin())
    k, a, b = _blocked_on_line(w)
    _, cmd = _go(w)
    off = (w.at(a, b, 0.4)[0], a[1] + 0.3)
    w.state[CLEANER_NAME] = "BLOCKED"
    for _ in range(23):
        w.step(obstacle=(*off, "unknown"))
    ask = _asks(w)[-1]
    step = w.t._clean_plan.grid.res
    assert _s_of(a, b, (ask.x, ask.y)) == pytest.approx(0.30 + step, abs=1e-6)
    assert off not in w.job.boxes


def test_after_the_moves_a_failed_rejoin_leg_is_a_failed_start_leg():
    w = World(params=_rejoin(clean_box_rejoin_moves=0))
    k, a, b = _blocked_on_line(w)
    _, cmd = _go(w)
    w.finish(cmd.goal_id, False, "NAV_FAILED")
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")
    assert ev.detail.startswith(f"line {k} ({cmd.x:.3f}, {cmd.y:.3f})")
    assert "Nav2 goal to the line start failed" in ev.detail and ", box at (" in ev.detail
    assert not w.events("CLEAN_REJOIN_MOVE") and k not in w.job.rejoins


def test_with_retry_on_a_failed_rejoin_leg_waits_for_the_lap_end():
    w = World(params=_rejoin(clean_box_rejoin_moves=0, clean_box_retry=True))
    k, _, _ = _blocked_on_line(w)
    _, cmd = _go(w)
    w.finish(cmd.goal_id, False, "NAV_FAILED")
    assert w.job.retry == [k] and not _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")


def test_a_rejoined_line_blocked_again_is_uncleaned():
    w = World(params=_rejoin())
    k, a, b = _blocked_on_line(w)
    _, cmd = _go(w)
    w.pos[CLEANER_NAME] = (cmd.x, cmd.y)
    w.finish(cmd.goal_id)
    w.step()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.38)
    n = len(_asks(w))
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.48), "unknown"))
    assert len(_asks(w)) == n
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")
    assert ev.detail.startswith(f"line {k} ({w.at(a, b, 0.38)[0]:.3f}")


def test_a_new_lap_forgets_the_rejoin():
    w = World(params=_rejoin())
    _blocked_on_line(w)
    job = w.job
    w.t._clean_start_lap(w.t._robots[CLEANER_NAME], job, w.now + 1.0)
    assert job.rejoins == {} and job.rejoined == [] and job.cleaned == []


def test_mark_book_checks_still_reach_the_mark_book():
    w = World(params=_rejoin())
    _blocked_on_line(w)
    assert w.t._rejoin_answer(CLEANER_NAME, 1, CLEAR) is False


# ---- 첫 검토 반영 ----
def test_giving_up_the_box_gap_while_asking_leaves_the_rejoin_line_not_the_next():
    w = World(params=_rejoin(clean_box_stuck_max=1))
    k, a, b = _blocked_on_line(w)
    nxt = w.job.queue[0]
    w.job.box_stuck = 1
    m = w.t._robots[CLEANER_NAME]
    w.t._box_give_up(m, w.job, [w.job.rejoins[k].box])
    w.out += w.t.take_output()
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")
    assert "and cannot leave the box gap after 1 tries, box at (" in ev.detail
    assert not _ev(w, "CLEAN_LINE_UNCLEANED", f"{nxt} (") and nxt in w.job.queue
    assert k not in w.job.rejoins


def test_a_clear_answer_after_the_wait_counts_as_no_answer():
    w = World(params=_rejoin())
    k, _, _ = _blocked_on_line(w)
    ask = _asks(w)[-1]
    w.now += REJOIN_ANSWER_S + 0.1  # 후진 중이라 줄을 고르지 않는 사이 시간이 지났다
    _answer(w, CLEAR, ask)
    assert not w.events("CLEAN_REJOIN")
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")
    assert "did not answer the clear check" in ev.detail


def test_the_cleaned_front_of_a_rejoined_line_stays_in_the_lap_coverage(monkeypatch):
    w = World(params=_rejoin())
    k, a, b = _blocked_on_line(w)
    _go(w)
    assert w.job.cleaned == [(a, pytest.approx(w.at(a, b, 0.1)))]
    seen = []
    plan = w.t._clean_plan
    monkeypatch.setattr(type(plan), "covered", lambda self, segs: seen.append(list(segs)) or 0.5)
    w.job.done.append(k)
    w.t._clean_lap_report(w.t._robots[CLEANER_NAME], w.job, "at P-1")
    assert (a, pytest.approx(w.at(a, b, 0.1))) in seen[-1]


def test_a_second_line_rejoin_keeps_the_first_lines_state():
    w = World(params=_rejoin())
    k, a, b = _blocked_on_line(w)
    _go(w)
    m, job = w.t._robots[CLEANER_NAME], w.job
    # 첫 줄 복귀 다리가 미뤄진 사이 다른 줄 j가 줄 위에서 막혔다
    w.t._clean_cancel(m, job)
    job.leg = None
    job.queue.remove(k)
    job.waiting.append(k)
    lines = w.t._clean_plan.lines
    j = next(i for i, (c, d) in enumerate(lines) if i != k and math.dist(c, d) >= 0.5 and c[0] < d[0])
    c, d = job.segs[j]
    w.pos[CLEANER_NAME] = w.at(c, d, 0.1)
    w.report(obstacle=(*w.at(c, d, 0.2), "unknown"))
    w.t._clean_box(m, job, j, "blocked for 2 s")
    w.out += w.t.take_output()
    assert set(job.rejoins) == {k, j} and job.rejoins[k].going and job.rejoins[j].check


# ---- 두 번째 검토 반영 ----
def test_no_answer_expires_even_while_backing_up():
    w = World(params=_rejoin())
    k, a, b, _ = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.15), "unknown"))  # 몸 틈 안: 후진을 보낸다
    w.state[CLEANER_NAME] = "MOVING"
    assert w.job.leg is not None and w.job.leg.kind == "box_back"
    for _ in range(round(REJOIN_ANSWER_S / 0.1) + 2):
        w.step()  # 후진 goal은 끝나지 않았다
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")
    assert "did not answer the clear check in time" in ev.detail


def test_an_answer_at_exactly_the_wait_counts_as_no_answer():
    w = World(params=_rejoin())
    k, _, _ = _blocked_on_line(w)
    [r] = w.job.rejoins.values()
    w.now = r.asked_at + REJOIN_ANSWER_S
    _answer(w, CLEAR)
    assert not w.events("CLEAN_REJOIN") and _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")


def test_a_deferred_rejoin_line_still_goes_by_a_nav_goal():
    w = World(params=_rejoin())
    k, a, b = _blocked_on_line(w)
    ask = _asks(w)[-1]
    _go(w)
    m, job = w.t._robots[CLEANER_NAME], w.job
    w.t._clean_cancel(m, job)
    job.leg = None
    job.box_nav = False  # 다른 줄의 시작점 Nav2 다리가 끝나 공통 표시가 꺼졌다
    w.step()
    leg = job.leg
    assert leg is not None and leg.kind == LINE_NAV and leg.line == k
    assert w.moves("nav_goal")[-1].x == pytest.approx(ask.x) and k in job.rejoins


# ---- 갇힘 상한은 막힌 다리의 줄만(12-09 밤): 세 번째 검토 지적 ----
def test_an_expired_check_before_the_stuck_limit_does_not_give_up_the_next_line(monkeypatch):
    w = World(params=_rejoin(clean_box_stuck_max=2))
    k, a, b, _ = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    monkeypatch.setattr(w.t._clean_plan, "clear", lambda pts: False)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.15), "unknown"))  # 몸 틈 안인데 뒤가 막힘
    w.state[CLEANER_NAME] = "IDLE"
    assert w.job.rejoins[k].check and w.job.box_stuck == 1
    nxt = w.job.queue[0]
    for _ in range(round(2 * w.params.clean_retry_s / 0.1) + 2):
        w.step()
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{k} (")
    assert "did not answer the clear check in time" in ev.detail  # 만료가 상한보다 먼저
    [give] = w.events("CLEAN_BOX_GIVE_UP")
    assert f"line {k} is already left uncleaned, no other line given up" in give.detail
    assert nxt not in w.job.uncleaned


def test_with_nav_quit_a_blocked_rejoin_leg_moves_on_along_the_line_without_backing_up(monkeypatch):
    # 줄 복귀 다리는 물러나지만 않고, 줄은 7절 규칙대로 더 앞 지점으로 옮겨 다시 묻는다
    w = World(params=_rejoin(clean_box_retry=True, clean_box_nav_quit=True, clean_box_stuck_max=3))
    k, a, b = _blocked_on_line(w)
    leg, cmd = _go(w)
    here = w.at(a, b, 0.05)
    w.job.boxes.append((here[0], here[1] + 0.05))
    monkeypatch.setattr(w.t._clean_plan, "clear", lambda pts: False)
    w.pos[CLEANER_NAME] = here
    asks = len(_asks(w))
    _blocked(w, w.params.clean_blocked_s + 0.3)
    assert _ev(w, "CLEAN_NAV_QUIT", k) and w.events("CLEAN_REJOIN_MOVE")
    assert len(_asks(w)) == asks + 1 and not w.events("CLEAN_STUCK")
