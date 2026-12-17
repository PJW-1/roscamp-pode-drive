"""청소 줄 겹침의 움직임 예측(clean_conflict predict): 쥔 지점 대신 운반 로봇이 곧 지날 띠로 본다.

교통 층(ZoneTraffic)만 v7 지도로 세우고 보고와 결과를 손으로 넣는다(test_zone_cleaning의 World).
운반 pode1은 E-2 -> E-3 -> Q2로 동쪽으로 가고, 청소 로봇은 나가기를 끝내 출발점(0.1375, 0.2875)에 있다.
"""
from __future__ import annotations

import math
from dataclasses import replace

import pytest
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.cleaning import BACK, HOME, LINE, LINES, YIELD
from fleet_core.traffic.zone.routes import Route
from test_zone_cleaning import CLEANER_NAME, World
from test_zone_clean_conflict import _traffic

# 아래 통로 동쪽 줄 13(0.66 -> 1.26, y 0.2375)과 그 아래 줄 12. 줄 2(y 0.4875)는 E-2 · E-3 통로에서 멀다
EAST, BELOW, FREE = 13, 12, 2


def _params(mode):
    return replace(load_params(), clean_conflict=mode)


def _out_done(mode):
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=_params(mode))
    w.step()
    out = w.moves()[-1]
    w.pos[CLEANER_NAME] = (out.x, out.y)
    w.report()
    w.finish(out.goal_id)
    assert w.job.stage == LINES
    return w


def _drive_east(w, x0=0.38, steps=3):
    """pode1이 E-2에서 동쪽으로 달린다(2 cm씩). 남은 route는 E-2 -> E-3 -> Q2."""
    site, m = w.site, w.t._robots["pode1"]
    m.route = Route("Q2", [site.edge("E-2", "E-3"), site.edge("E-3", "Q2")])
    for i in range(steps):
        w.pos["pode1"] = (x0 + 0.02 * i, 0.24)
        w.step()
    return m


def _lines_sent(w):
    return [e for e in w.events("CLEAN_SENT") if e.detail.startswith("line ")]


def test_default_is_hold_and_unknown_modes_are_refused():
    assert load_params().clean_conflict == "hold"
    with pytest.raises(ValueError):
        _params("guess")


# ---- (a) 쥔 공유 지점은 그것만으로 막지 않는다 ----
@pytest.mark.parametrize(("mode", "why"), [("hold", "E-2 is held by pode1"), ("predict", "")])
def test_a_node_held_far_from_its_holder(mode, why):
    t, me, other, leg = _traffic(clean_conflict=mode)
    assert t.grants.take("pode1", [], ["E-2"])  # pode1은 Q2에 서 있다: E-2에서 1.3 m
    assert t._clean_conflict(me, leg) == why
    sent, refusal = t._clean_admit(me, leg)
    if mode == "predict":
        # 보내되 남이 쥔 지점은 쥐지 않는다
        assert refusal == "" and sent.nodes == ()
    else:
        assert refusal == why
    assert t.grants.node_holder("E-2") == "pode1"


def test_predict_does_not_take_a_node_another_robot_waits_for():
    t, me, other, leg = _traffic(clean_conflict="predict")
    t.grants.note_waiting("pode1", ("E-2",))
    sent, refusal = t._clean_admit(me, leg)
    assert refusal == "" and sent.nodes == ()
    assert t.grants.node_holder("E-2") == ""


def test_predict_still_refuses_a_node_outside_the_shared_zones():
    t, me, other, leg = _traffic(clean_conflict="predict")
    leg = replace(leg, nodes=("W",))
    assert t._clean_conflict(me, leg) == "W is in WORK_DOCK, not a shared zone"


# ---- (b) 서 있는 로봇만 "stands near" ----
def test_only_a_standing_robot_stands_near():
    t, me, other, leg = _traffic(clean_conflict="predict")
    now = [0.0]
    t._clock = lambda: now[0]
    other.x, other.y = 0.38, 0.47  # 다리에서 0.17 m, route가 없어 띠는 이 한 점(0.20 안)
    t._clean_strip = lambda o: [(5.0, 5.0)]  # 띠는 멀리 두고 서 있음만 본다
    t._cleaners["pode3"].motion.clear()  # tick이 Q2에서 본 기록을 지운다
    assert t._clean_conflict(me, leg) == "pode1 stands near"  # 처음 보면 서 있다고 본다
    now[0], other.x = 0.5, 0.42  # 0.5 s에 4 cm: 달린다
    assert t._clean_conflict(me, leg) == ""
    now[0] = 0.5 + t.params.clean_still_s  # 그 자리에 clean_still_s 서 있다
    assert t._clean_conflict(me, leg) == "pode1 stands near"


# ---- (c)(d) 곧 지날 띠에 닿는 줄은 건너뛰고 다른 줄을 보낸다 ----
def test_the_strip_runs_from_the_robot_along_its_route_for_predict_s():
    w = _out_done("predict")
    m = _drive_east(w)
    strip = w.t._clean_strip(m)
    p = w.params
    assert strip[0] == (m.x, m.y)
    length = sum(math.dist(a, b) for a, b in zip(strip, strip[1:]))
    assert length == pytest.approx(p.clean_predict_s * max(p.nav_speed_mps, p.follow_speed_mps))
    assert strip[1] == w.site.node_pose("E-3")


def test_a_line_crossing_a_moving_robots_strip_is_passed_over_for_a_free_line():
    w = _out_done("predict")
    job = w.job
    job.queue = [EAST, BELOW, FREE] + [k for k in job.queue if k not in (EAST, BELOW, FREE)]
    _drive_east(w)
    sent = _lines_sent(w)
    assert sent and sent[0].detail.startswith(f"line {FREE} ")
    later = w.events("CLEAN_LINE_LATER")
    assert later and later[0].detail.startswith(f"line {FREE} before [{EAST}, {BELOW}")
    assert f"meets pode1's next {w.params.clean_predict_s:g} s" in later[0].detail
    # 건너뛴 줄은 순서 그대로 남고 미룸으로 세지 않는다
    assert job.queue[:2] == [EAST, BELOW]
    assert not job.deferrals and not w.events("CLEAN_LINE_WAIT")


def test_hold_waits_in_front_of_the_first_line_instead():
    w = _out_done("hold")
    job = w.job
    job.queue = [EAST, BELOW, FREE] + [k for k in job.queue if k not in (EAST, BELOW, FREE)]
    _drive_east(w)
    assert not _lines_sent(w)
    waits = w.events("CLEAN_LINE_WAIT")
    assert waits and waits[0].detail.startswith(f"line {EAST}: ")


# ---- (e) 지나가면 바로 간다 ----
def test_the_wait_ends_as_soon_as_the_robot_has_passed():
    w = _out_done("predict")
    job = w.job
    job.queue = [EAST, BELOW]
    m = _drive_east(w)
    assert not _lines_sent(w)
    waits = w.events("CLEAN_LINE_WAIT")
    assert waits and waits[0].detail == f"line {EAST}: meets pode1's next 6 s"
    # pode1이 줄 13 동쪽 끝을 지나 Q2 앞에 왔다(E-3 -> Q2 위)
    m.route.done = 1
    passed_at = w.now
    x = 1.51
    while not _lines_sent(w) and w.now < passed_at + w.params.clean_wait_check_s + 0.15:
        w.pos["pode1"] = (x, 0.16)
        x = min(x + 0.012, 1.66)
        w.step()
    # 다음 다시 보기(clean_wait_check_s 안)에서 바로 보낸다
    sent = _lines_sent(w)
    assert sent and sent[0].detail.startswith(f"line {EAST} ")
    assert not job.deferrals


def test_nothing_free_for_wait_max_defers_as_today():
    w = _out_done("predict")
    job = w.job
    job.queue = [EAST, BELOW]
    m = _drive_east(w)
    for _ in range(round(w.params.clean_wait_max_s / 0.1) + 5):
        w.pos["pode1"] = (0.44, 0.24)  # 그 자리에서 달리는 것처럼 띠는 그대로
        m.route.done = 0
        w.step()
    deferred = w.events("CLEAN_LINE_DEFERRED")
    assert deferred and deferred[0].detail.startswith(f"line {EAST} (1): ")


def _at_refuge(mode):
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=_params(mode))
    w.step()
    job = w.job
    w.out.clear()
    job.stage, job.refuge = HOME, True
    job.home_until = w.now + w.params.clean_yield_wait_s
    w.t._robots[CLEANER_NAME].goal = None
    job.goal_id = None
    return w


@pytest.mark.parametrize(("mode", "leaves"), [("hold", False), ("predict", True)])
def test_the_refuge_wait_ends_when_the_way_out_is_free(mode, leaves):
    w = _at_refuge(mode)
    w.step()
    w.step()
    assert bool(w.events("CLEAN_SENT")) is leaves
    assert (w.job.stage != HOME) is leaves


def test_the_refuge_wait_holds_while_a_transport_is_about_to_pass_the_way_out():
    w = _at_refuge("predict")
    site, m = w.site, w.t._robots["pode1"]
    # pode1이 E-2에서 E-1(나가는 길 끝 옆)로 온다
    m.route = Route("E-1", [site.edge("E-2", "E-1")])
    for x in (0.38, 0.36, 0.34):
        w.pos["pode1"] = (x, 0.24)
        w.step()
    assert not w.events("CLEAN_SENT") and w.job.stage == HOME
    m.route.done = 1  # 지나서 E-1에 섰다가 떠났다
    m.route = None
    w.pos["pode1"] = site.node_pose("P-3")
    w.step()
    w.step()
    assert w.events("CLEAN_SENT")


# ---- (f) 비키기: 운반 로봇이 가는 쪽으로 앞서 달아나지 않는다 ----
# 위 통로 서쪽 끝: pode1은 M_E -> O_IN 위 (0.9, 0.598)에서 서쪽으로 오고(6 s 띠가 O_IN까지),
# 청소 로봇은 O_IN 옆 (0.438, 0.613)에 서 있다
YIELD_AT = (0.438, 0.613)


def _coming_west(mode):
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=_params(mode))
    w.pos[CLEANER_NAME] = YIELD_AT
    w.step()
    t, site = w.t, w.site
    me, other = t._robots[CLEANER_NAME], t._robots["pode1"]
    other.x, other.y = 0.9, 0.598
    other.route = Route("O_IN", [site.edge("M_E", "O_IN")])
    me.yaw = 0.0
    return w, me, other


def _along_aside(w, me, other, end):
    u = w.t._clean_travel(me, other)
    dx, dy = end[0] - me.x, end[1] - me.y
    return dx * u[0] + dy * u[1], abs(dy * u[0] - dx * u[1])


def test_the_yield_spot_is_aside_not_ahead_of_the_transport():
    w, me, other = _coming_west("predict")
    along, aside = _along_aside(w, me, other, w.t._clean_yield_leg(me, other).points[-1])
    assert along <= aside
    # 비키기 전체에서도 옆으로 간다(후진은 서쪽이라 하지 않는다)
    assert w.t._clean_backup_leg(me, other) is None
    assert w.t._clean_make_way(me, other, "test")
    assert w.job.leg.kind == YIELD
    along, aside = _along_aside(w, me, other, w.job.leg.points[-1])
    assert along <= aside


def test_backing_up_along_its_way_is_refused_in_predict_only():
    for mode, refused in (("hold", False), ("predict", True)):
        w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=_params(mode))
        w.step()
        t, site = w.t, w.site
        me, other = t._robots[CLEANER_NAME], t._robots["pode1"]
        other.x, other.y = site.node_pose("E-3")
        other.route = Route("Q2", [site.edge("E-3", "Q2")])
        me.x, me.y, me.yaw = 1.0, 0.22, math.pi  # 마주 본다: 후진은 동쪽, 운반 로봇이 가는 쪽
        u = t._clean_travel(me, other)
        assert u[0] > 0.99
        assert t._along_its_way((me.x, me.y), (me.x + 1.0, me.y), u) is refused


def test_a_line_leg_is_still_kind_line():
    w = _out_done("predict")
    _drive_east(w)
    assert w.job.leg is not None and w.job.leg.kind == LINE and w.job.leg.line == FREE


# ---- (g) 끝에서 갇히는 줄: Q1 · Q2 옆 구석(12-14 통합 판 2 · 3) ----
# 줄 10은 (1.8625, 0.2875) -> (1.6625, 0.2875). 구석에서 나가는 길은 아래 통로(서쪽)뿐이라,
# 운반 로봇이 Q2에 서면 청소 로봇은 비킬 곳도 집으로 갈 길도 없다
POCKET = 10


def _bound_for_w(w, granted):
    """pode1이 E-2에서 동쪽으로 달려 W로 간다. 남은 route E-2 -> E-3 -> Q2 -> Q1 -> W, 앞 granted 구간을 쥐었다."""
    site, m = w.site, w.t._robots["pode1"]
    m.route = Route("W", [site.edge("E-2", "E-3"), site.edge("E-3", "Q2"), site.edge("Q2", "Q1"),
                          site.edge("Q1", "W")], granted=granted)
    for i in range(3):
        w.pos["pode1"] = (0.38 + 0.02 * i, 0.24)
        w.step()
    return m


def _at_line_9_end(granted):
    """줄 9를 마치고 그 끝(1.8625, 0.2375)에 섰다. 다음 줄 10은 구석 안이라 옮겨 가는 길이 없다."""
    w = _out_done("predict")
    w.pos[CLEANER_NAME] = w.job.segs[9][1]
    m = _bound_for_w(w, granted)
    me = w.t._robots[CLEANER_NAME]
    a, b = w.job.segs[POCKET]
    return w, me, m, w.t._leg(LINE, f"clean_line_{POCKET}", [(me.x, me.y), a, b], None, POCKET)


def test_a_line_ending_on_a_transports_way_is_held_to_its_base_in_predict():
    w, me, m, leg = _at_line_9_end(granted=2)  # pode1은 Q2까지 쥐었다
    # 6 s 띠는 구석에 닿지 않는다: 띠만 보면 줄 10을 보낸다(12-14 판 3에서 그렇게 갇혔다)
    assert not w.t._ways_meet(leg.points, w.t._clean_strip(m), w.params.clean_predict_reach_m)
    assert w.t._clean_predict_conflict(me, leg) == "ends on pode1's way, its base passes near"


def test_the_pocket_line_goes_while_the_transport_has_not_taken_the_way_there():
    w, me, m, leg = _at_line_9_end(granted=0)  # 아직 아무 구간도 쥐지 않았다: 띠만 본다
    assert w.t._clean_predict_conflict(me, leg) == ""


@pytest.mark.parametrize(("granted", "sent"), [(2, False), (0, True)])
def test_the_line_scan_holds_the_pocket_line_to_the_base_only(granted, sent):
    """줄 고르기(_clean_scan)와 보내기(_clean_admit)도 같은 규칙: Q2까지 쥔 pode1이 오면 줄 10을 보내지 않는다."""
    w = _out_done("predict")
    w.pos[CLEANER_NAME] = w.job.segs[9][1]
    w.job.queue = [POCKET] + [k for k in w.job.queue if k != POCKET]
    _bound_for_w(w, granted)
    assert any(e.detail.startswith(f"line {POCKET} ") for e in _lines_sent(w)) is sent
    why = [o.detail for o in w.out if getattr(o, "code", "").startswith("CLEAN_LINE")]
    assert any("ends on pode1's way, its base passes near" in d for d in why) is not sent


def test_the_pocket_line_goes_when_no_transport_is_bound_there():
    w = _out_done("predict")
    w.job.queue = [POCKET, FREE] + [k for k in w.job.queue if k not in (POCKET, FREE)]
    w.step()
    w.step()
    sent = _lines_sent(w)
    assert sent and sent[0].detail.startswith(f"line {POCKET} ")


# ---- (h) 비켜 주는 로봇이 달려도 그 옆으로는 지나지 않는다(12-14 통합 판 2: 0.12 m 닿음) ----
def test_a_way_out_does_not_pass_beside_the_moving_transport_it_leaves():
    t, me, other, _ = _traffic(clean_conflict="predict")
    site, now = t.site, [0.0]
    t._clock = lambda: now[0]
    me.x, me.y = 1.695, 0.292  # 줄 10 끝 옆
    other.route = Route("W", [site.edge("E-3", "Q2"), site.edge("Q2", "Q1"), site.edge("Q1", "W")],
                        granted=3)
    leg = t._leg(BACK, "E-1", [(me.x, me.y), site.node_pose("GAP_S"), site.node_pose("E-2")], None)
    other.x, other.y = 1.531, 0.113  # 다리에서 0.16 m
    t._cleaners["pode3"].motion.clear()
    assert t._clean_predict_conflict(me, leg, "pode1") == "pode1 stands near"  # 처음 보면 서 있다
    now[0], other.x = 0.5, 1.571  # 0.5 s에 4 cm: Q2로 달린다
    assert not t._standing(me, other)
    assert t._clean_predict_conflict(me, leg, "pode1") == "passes near pode1"
    # 다리에서 먼 로봇은 이 까닭으로 막지 않는다(가운데 통로, 다리에서 0.3 m 넘게)
    now[0], other.x, other.y = 1.0, 0.90, 0.55
    assert t._clean_predict_conflict(me, leg, "pode1") != "passes near pode1"


# ---- (g) 주차해 선 운반 로봇은 곧 지날 띠가 아니라 자리로만 본다(hold와 같은 거리) ----
def test_a_parked_transport_is_judged_by_where_it_stands():
    w = _out_done("predict")
    t, me, other = w.t, w.t._robots[CLEANER_NAME], w.t._robots["pode1"]
    reach, wide = w.params.clean_conflict_reach_m, w.params.clean_predict_reach_m
    assert t._idle_parked(other) and reach < wide
    y = other.y + (reach + wide) / 2  # 자리 거리 밖, 띠 거리 안
    leg = t._leg(LINE, "x", [(other.x + 0.5, y), (other.x, y)], None, BELOW)
    assert t._clean_predict_conflict(me, leg) == ""
    near = t._leg(LINE, "x", [(other.x + 0.5, y - wide + reach), (other.x, y - wide + reach)], None, BELOW)
    assert t._clean_predict_conflict(me, near) == "pode1 stands near"
    # 막 멈춰 아직 clean_still_s가 안 지났어도 자리로 막는다
    w.job.motion["pode1"] = (w.now, (other.x, other.y))
    assert not t._standing(me, other)
    assert t._clean_predict_conflict(me, near) == "pode1 stands near"
    me.x, me.y = other.x, y
    w.job.goal_id = None
    assert t._clean_meeting(me, w.job) == (None, "")
