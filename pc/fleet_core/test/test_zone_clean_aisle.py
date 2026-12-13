"""남쪽 통로 미루기(clean_aisle_defer, 12-13 사용자 결정 방법 ①).

청소 로봇이 통로 밖에서 통로 줄로 처음 들어가기 전에, 곧 통로를 지날 운반 일이 있으면 통로 줄을 모두
미루고(CLEAN_LINE_DEFERRED, 미룸 상한에 세지 않음) 다른 줄을 먼저 하거나 집에서 기다린다.
집에서 clean_aisle_wait_max_s를 넘기면 그래도 들어간다. 통로 안에서는 다음 줄을 검사하지 않는다.
"""
from __future__ import annotations

import math
from dataclasses import replace

import pytest
import yaml

from fleet_core.common.params import FleetParams, load_params
from fleet_core.traffic.zone.cleaning import BACK, BAY_IN, HOME, LINE, LINES
from test_zone_cleaning import CLEANER_NAME, World

BOX = (0.55, 0.05, 1.95, 0.30)


def _inside(p, box=BOX) -> bool:
    return box[0] <= p[0] <= box[2] and box[1] <= p[1] <= box[3]


def _world(on=True, carrier_at="P-2", **kw):
    params = replace(load_params(), clean_aisle_defer=on, **kw)
    return World(starts={CLEANER_NAME: "P-1", "pode1": carrier_at}, params=params)


def _aisle_lines(w) -> list:
    """두 끝이 모두 통로 상자 안인 줄(v7은 남쪽 통로 줄)."""
    return [k for k, (a, b) in enumerate(w.job.segs) if _inside(a) and _inside(b)]


def _out_done(w):
    """나가기 다리를 끝내고 줄 단계에서 출발점에 선다(통로 밖)."""
    w.step()
    out = w.moves()[-1]
    w.pos[CLEANER_NAME] = (out.x, out.y)
    w.report()
    w.finish(out.goal_id)
    assert w.job.stage == LINES and not _inside(w.pos[CLEANER_NAME])


def _work_for_pode1(w):
    """pode1에 작업대 배차를 준다(칸 P-2에서 작업대로 가는 길은 남쪽 통로를 지난다)."""
    w.t.on_dispatch(41, w.t._work, "pode1")
    w.out += w.t.take_output()


def _sent_line(w):
    leg = w.job.leg
    return leg.line if leg is not None and leg.kind == LINE else None


def _aisle_deferrals(w):
    return [e for e in w.events("CLEAN_LINE_DEFERRED") if "(aisle)" in e.detail]


def test_the_v7_aisle_lines_are_the_south_aisle_lines():
    w = _world()
    _out_done(w)
    lines = _aisle_lines(w)
    assert len(lines) >= 4
    assert all(max(a[1], b[1]) < 0.30 for a, b in (w.job.segs[k] for k in lines))


def test_off_by_default():
    assert FleetParams.__dataclass_fields__["clean_aisle_defer"].default is False
    assert load_params().clean_aisle_defer is False


def test_off_takes_the_aisle_line_even_with_work_ahead():
    w = _world(on=False)
    _out_done(w)
    k = _aisle_lines(w)[0]
    w.job.queue = [k] + [i for i in w.job.queue if i != k]
    _work_for_pode1(w)
    w.step()
    assert _sent_line(w) == k
    assert not _aisle_deferrals(w)


def test_work_ahead_holds_every_aisle_line_and_does_the_other_lines_first():
    w = _world()
    _out_done(w)
    aisle = _aisle_lines(w)
    other = next(i for i in w.job.queue if i not in aisle)
    w.job.queue = [*aisle, other]
    _work_for_pode1(w)
    w.step()
    assert _sent_line(w) == other
    assert w.job.aisle_held == aisle
    assert len(_aisle_deferrals(w)) == 1
    assert "pode1" in _aisle_deferrals(w)[0].detail
    # 미룸 상한(clean_defer_limit)에 세지 않는다: 줄을 포기하지 않는다
    assert all(w.job.deferrals.get(k, 0) == 0 for k in aisle)
    assert not w.events("CLEAN_LINE_SKIPPED")


def test_no_work_ahead_enters_the_aisle():
    w = _world()
    _out_done(w)
    k = _aisle_lines(w)[0]
    w.job.queue = [k] + [i for i in w.job.queue if i != k]
    w.step()
    assert _sent_line(w) == k
    assert not _aisle_deferrals(w)


def test_an_open_call_counts_as_work_ahead_for_a_carrier_at_an_aisle_bay():
    w = _world()
    _out_done(w)
    k = _aisle_lines(w)[0]
    w.job.queue = [k] + [i for i in w.job.queue if i != k]
    w.t._open_calls.append(77)
    assert "pode1" in w.t._aisle_busy(w.t._robots[CLEANER_NAME])


def test_a_carrier_at_a_bay_off_the_aisle_without_a_route_does_not_count():
    w = _world(carrier_at="O_OUT")
    _out_done(w)
    w.t._open_calls.append(77)
    pode1 = w.t._robots["pode1"]
    pode1.route = None
    assert w.t._aisle_busy(w.t._robots[CLEANER_NAME]) == ""


def test_inside_the_aisle_the_next_line_is_not_checked():
    w = _world()
    _out_done(w)
    aisle = _aisle_lines(w)
    a, _ = w.job.segs[aisle[1]]
    w.pos[CLEANER_NAME] = a
    w.report()
    assert _inside(a)
    w.job.queue = [aisle[1]] + [i for i in w.job.queue if i != aisle[1]]
    _work_for_pode1(w)
    w.step()
    assert _sent_line(w) == aisle[1]
    assert not _aisle_deferrals(w)


def test_once_an_aisle_line_is_sent_the_aisle_is_not_checked_again_in_the_lap():
    w = _world()
    _out_done(w)
    aisle = _aisle_lines(w)
    w.job.queue = [aisle[0]] + [i for i in w.job.queue if i != aisle[0]]
    w.step()
    assert _sent_line(w) == aisle[0] and w.job.aisle_go
    # 비키기 등으로 통로 밖에 나와 있다가 다음 통로 줄로 돌아가도 미루지 않는다
    line = w.moves()[-1]
    w.pos[CLEANER_NAME] = w.site.node_pose("E-1")
    w.report()
    w.finish(line.goal_id)
    w.job.queue = [aisle[1]] + [i for i in w.job.queue if i != aisle[1]]
    _work_for_pode1(w)
    w.step()
    assert not _aisle_deferrals(w)
    assert w.job.aisle_held == []


def test_off_never_marks_the_aisle():
    w = _world(on=False)
    _out_done(w)
    aisle = _aisle_lines(w)
    w.job.queue = [aisle[0]] + [i for i in w.job.queue if i != aisle[0]]
    w.step()
    assert _sent_line(w) == aisle[0]
    assert not w.job.aisle_go and w.job.aisle_held == [] and w.job.aisle_home_since is None


def _only_aisle_left_with_work(w):
    _out_done(w)
    aisle = _aisle_lines(w)
    w.job.queue, w.job.waiting = list(aisle), []
    w.job.edge_lap = w.job.lap
    _work_for_pode1(w)
    return aisle


def _home(w):
    """집 다리와 칸 들어가기를 끝내고 집 자리에 선다."""
    assert w.job.stage == BACK and w.job.leg.kind == BACK
    back = w.moves()[-1]
    w.pos[CLEANER_NAME] = (back.x, back.y)
    w.report()
    w.finish(back.goal_id)
    w.step()
    assert w.job.leg.kind == BAY_IN
    w.pos[CLEANER_NAME] = w.job.leg.points[-1]
    w.report()
    w.t.on_retreat_result(CLEANER_NAME, w.job.goal_id, True, "")
    w.out += w.t.take_output()


def test_only_aisle_lines_left_with_work_ahead_goes_home_and_waits_there():
    w = _world()
    aisle = _only_aisle_left_with_work(w)
    w.step()
    _home(w)
    assert w.job.stage == HOME and w.job.aisle_home_since is not None
    assert w.job.aisle_held == aisle
    assert not w.events("CLEAN_LAP_DONE")  # 바퀴는 끝나지 않았다
    at_home = [e for e in w.events("CLEAN_AT_HOME") if "aisle" in e.detail]
    assert len(at_home) == 1
    sent = len(w.moves())
    for _ in range(100):  # 10 s: 상한(60 s) 전에는 일이 있는 동안 집에 선다
        w.step()
    assert len(w.moves()) == sent and w.job.stage == HOME
    assert not w.events("CLEAN_STUCK")


def test_after_the_wait_cap_it_enters_the_aisle_even_with_work_ahead():
    w = _world(clean_aisle_wait_max_s=3.0)
    aisle = _only_aisle_left_with_work(w)
    w.step()
    _home(w)
    for _ in range(40):
        w.step()
        if w.job.stage != HOME:
            break
    assert w.job.stage != HOME and w.job.aisle_held == []
    ends = w.events("CLEAN_AISLE_WAIT_END")
    assert len(ends) == 1 and "pode1" in ends[0].detail
    # 나가서 통로 줄로 간다(일이 남아 있어도 다시 미루지 않는다)
    out = w.moves()[-1]
    w.pos[CLEANER_NAME] = (out.x, out.y)
    w.report()
    w.finish(out.goal_id)
    w.step()
    # 통로 줄을 보내거나, 운반 로봇이 쥔 지점 때문에 그 줄에서 보통의 줄 기다림에 든다(다시 미루지 않는다)
    waits = [e for e in w.events("CLEAN_LINE_WAIT") if int(e.detail.split()[1].rstrip(":")) in aisle]
    assert _sent_line(w) in aisle or waits
    assert w.job.queue[0] in aisle or _sent_line(w) in aisle
    assert len(_aisle_deferrals(w)) == 1


def test_waiting_at_home_leaves_as_soon_as_the_work_is_gone():
    w = _world()
    _only_aisle_left_with_work(w)
    w.step()
    _home(w)
    w.step()
    assert w.job.stage == HOME
    w.t.on_dispatch_cancel(41)
    w.out += w.t.take_output()
    for _ in range(3):  # 운반 로봇의 경로는 다음 tick에 걷힌다
        w.step()
    assert w.job.stage != HOME
    ends = w.events("CLEAN_AISLE_WAIT_END")
    assert len(ends) == 1 and "clear" in ends[0].detail


def test_work_that_comes_and_goes_cannot_restart_the_wait_cap():
    # 집에서 "clear"로 나간 뒤 통로에 들기 전에 일이 다시 생겨도, 상한은 이 바퀴 첫 집 기다림부터 센다
    w = _world(clean_aisle_wait_max_s=3.0)
    aisle = _only_aisle_left_with_work(w)
    w.step()
    _home(w)
    w.step()
    assert w.job.stage == HOME
    w.t.on_dispatch_cancel(41)
    w.out += w.t.take_output()
    for _ in range(3):
        w.step()
    assert w.job.stage != HOME
    out = w.moves()[-1]
    for _ in range(40):  # 나가는 동안 상한(첫 집 기다림부터 3 s)이 지난다
        w.step()
    _work_for_pode1(w)
    w.pos[CLEANER_NAME] = (out.x, out.y)
    w.report()
    w.finish(out.goal_id)
    w.step()
    assert len(_aisle_deferrals(w)) == 1  # 다시 미루지 않는다
    assert w.job.aisle_go and w.job.aisle_held == []
    assert w.job.queue[0] in aisle or _sent_line(w) in aisle
    ends = w.events("CLEAN_AISLE_WAIT_END")
    assert len(ends) == 2 and "pode1" in ends[1].detail


def test_an_out_of_service_carrier_at_a_bay_does_not_count():
    from fleet_core.traffic.mission import OUT_OF_SERVICE
    w = _world()
    _out_done(w)
    w.t._open_calls.append(77)
    pode1 = w.t._robots["pode1"]
    assert "pode1" in w.t._aisle_busy(w.t._robots[CLEANER_NAME])
    pode1.health.fault = OUT_OF_SERVICE
    assert w.t._aisle_busy(w.t._robots[CLEANER_NAME]) == ""


def test_a_new_lap_forgets_the_held_lines():
    w = _world()
    aisle = _only_aisle_left_with_work(w)
    w.step()
    assert w.job.aisle_held == aisle
    w.t._clean_start_lap(w.t._robots[CLEANER_NAME], w.job, w.now)
    assert w.job.aisle_held == [] and w.job.aisle_home_since is None and not w.job.aisle_go
    assert w.job.aisle_home_first is None


def _yaml_with(tmp_path, **extra):
    data = yaml.safe_load(open(load_params.__globals__["DEFAULT_PARAMS"], encoding="utf-8"))
    data.update(extra)
    path = tmp_path / "p.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    return path


def test_the_aisle_keys_load_from_a_file(tmp_path):
    p = load_params(_yaml_with(tmp_path, clean_aisle_defer=True, clean_aisle_box=[0.5, 0.0, 2.0, 0.3],
                               clean_aisle_bays=["P-2"], clean_aisle_wait_max_s=45.0))
    assert p.clean_aisle_defer is True
    assert tuple(p.clean_aisle_box) == (0.5, 0.0, 2.0, 0.3)
    assert tuple(p.clean_aisle_bays) == ("P-2",)
    assert p.clean_aisle_wait_max_s == 45.0


@pytest.mark.parametrize("box", [[0.5, 0.0, 2.0], [2.0, 0.0, 0.5, 0.3], [0.5, 0.3, 2.0, 0.0],
                                 [0.5, 0.0, "x", 0.3], [0.5, 0.0, math.inf, 0.3], "0.5,0,2,0.3"])
def test_a_bad_aisle_box_is_an_error(tmp_path, box):
    with pytest.raises(ValueError, match="clean_aisle_box"):
        load_params(_yaml_with(tmp_path, clean_aisle_box=box))


@pytest.mark.parametrize("bays", ["P-2", [2], [None]])
def test_bad_aisle_bays_are_an_error(tmp_path, bays):
    with pytest.raises(ValueError, match="clean_aisle_bays"):
        load_params(_yaml_with(tmp_path, clean_aisle_bays=bays))


def test_a_zero_wait_cap_is_an_error(tmp_path):
    with pytest.raises(ValueError, match="clean_aisle_wait_max_s"):
        load_params(_yaml_with(tmp_path, clean_aisle_wait_max_s=0.0))
