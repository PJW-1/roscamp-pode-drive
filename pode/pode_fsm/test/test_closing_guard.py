"""다가오면 멈춤(closing_guard)과 정체 규칙(ROS 없음, results/2026-12-23/closing_guard 2.1).

controller 쪽 막기가 closing_guard/state로 stop · dodge · wait를 내는 동안(0.5 s 안에 받은 것만) 정체 시계를
멈춘다. 한 번의 정체 구간마다 closing_guard_excuse_s까지만 봐주고, 그 뒤는 원래 규칙이 돈다.
상태 글을 받지 않으면(끔) 지금과 같다."""
import math

import pytest
from pode_fsm.backup import BackUp
from pode_fsm.core import BLOCKED, MOVING, RECOVERING, FsmParams, LimitSpeed, PodeFsm
from pode_fsm.nav_goal import MODE_NAV_GOAL

START = (0.35, 0.30, 0.0)
STOP = (0.95, 0.30, 0.0)
TARGET = (1.58, 0.30, 0.0)
STILL = (0.0, 0.0)
DRIVING = (0.12, 0.0)


def no_obstacle(_points):
    return False


def obstacle(_points):
    return True


def ready(**params):
    fsm = PodeFsm(FsmParams(**params), robot_id="pode1")
    fsm.tick(0.0, START, STILL, no_obstacle)
    return fsm


def drive(fsm):
    """0 s에 goal을 받고 5 s 동안 동쪽으로 0.60 m 가서 STOP에 선다."""
    cmds = fsm.move("g1", 0.0, "N_E", TARGET, [], START, mode=MODE_NAV_GOAL)
    for k in range(51):
        t = k * 0.1
        fsm.heartbeat(t)
        cmds += fsm.tick(t, (START[0] + 0.6 * t / 5.0, 0.30, 0.0), DRIVING, no_obstacle)
    return cmds


def stand(fsm, t0, t1, guard=None, pose=STOP, seen=no_obstacle):
    """t0 ~ t1을 0.1 s마다 서서 tick한다. guard(t)가 글을 주면 그 tick 앞에 받는다.
    돌려주는 것: (명령, 처음 RECOVERING이 된 시각)."""
    cmds, first, t = [], None, t0
    while t <= t1 + 1e-9:
        text = guard(t) if guard is not None else None
        if text is not None:
            fsm.see_guard(t, text)
        fsm.heartbeat(t)
        cmds += fsm.tick(t, pose, STILL, seen)
        if first is None and fsm.state() == RECOVERING:
            first = t
        t = round(t + 0.1, 6)
    return cmds, first


def between(a, b, text="stop"):
    return lambda t: text if a - 1e-9 <= t <= b + 1e-9 else None


def kinds(cmds):
    return [type(c).__name__ for c in cmds if not isinstance(c, LimitSpeed)]


# ---- Nav2 목표: 1 s 정체 규칙(LOCAL_YIELD) ----
def test_without_the_guard_standing_starts_the_local_yield_after_1_s():
    fsm = ready()
    drive(fsm)
    _, first = stand(fsm, 5.1, 7.0)
    assert first == pytest.approx(6.0)


def test_a_3_s_guard_stop_does_not_start_the_local_yield():
    fsm = ready()
    drive(fsm)
    _, first = stand(fsm, 5.1, 8.0, guard=between(5.1, 8.0))
    assert first is None and fsm.state() == MOVING
    assert fsm.take_guard_logs() == ["GUARD_EXCUSE start"]


def test_the_stall_clock_runs_again_when_the_guard_ends():
    fsm = ready()
    drive(fsm)
    _, first = stand(fsm, 5.1, 10.0, guard=between(5.1, 8.0, "dodge"))
    # 혼자면 6.0 s. 봐준 시간은 5.1 s부터 마지막 글(8.0 s) 뒤 0.5 s까지 3.4 s
    assert first == pytest.approx(9.4)
    logs = fsm.take_guard_logs()
    assert logs[0] == "GUARD_EXCUSE start"
    assert logs[1].startswith("GUARD_EXCUSE end after=") and logs[1].endswith("s")
    assert 2.9 <= float(logs[1].removeprefix("GUARD_EXCUSE end after=").removesuffix("s")) <= 3.5


def test_a_guard_stop_longer_than_the_cap_starts_the_local_yield():
    fsm = ready(closing_guard_excuse_s=3.0)
    drive(fsm)
    _, first = stand(fsm, 5.1, 12.0, guard=between(5.1, 12.0, "wait"))
    # 3 s를 봐준 뒤 원래 1 s 규칙
    assert first == pytest.approx(9.0)
    logs = fsm.take_guard_logs()
    assert logs[:2] == ["GUARD_EXCUSE start", "GUARD_EXCUSE limit"]


def test_the_default_cap_is_10_s():
    assert FsmParams().closing_guard_excuse_s == 10.0
    fsm = ready()
    drive(fsm)
    _, first = stand(fsm, 5.1, 18.0, guard=between(5.1, 18.0))
    assert first == pytest.approx(16.0)


def test_a_stale_guard_message_is_idle():
    fsm = ready()
    drive(fsm)
    # 5.1 s에 한 번만 받고 끊김: 0.5 s 뒤로는 막는 중이 아니다
    _, first = stand(fsm, 5.1, 8.0, guard=lambda t: "stop" if abs(t - 5.1) < 1e-9 else None)
    assert first == pytest.approx(6.5)  # 받은 뒤 0.5 s만 봐준다


@pytest.mark.parametrize("text", ["idle", "", "go", "STOP"])
def test_idle_or_unknown_text_excuses_nothing(text):
    fsm = ready()
    drive(fsm)
    _, first = stand(fsm, 5.1, 7.0, guard=between(5.1, 7.0, text))
    assert first == pytest.approx(6.0)
    assert fsm.take_guard_logs() == []


def test_without_guard_messages_the_commands_are_todays():
    a, b = ready(), ready()
    ca, cb = drive(a), drive(b)
    ca += stand(a, 5.1, 20.0)[0]
    cb += stand(b, 5.1, 20.0, guard=between(5.1, 20.0, "idle"))[0]
    assert ca == cb and a.state() == b.state()


def test_real_progress_starts_a_new_episode_with_a_full_cap():
    fsm = ready(closing_guard_excuse_s=2.0)
    drive(fsm)
    stand(fsm, 5.1, 6.6, guard=between(5.1, 6.6))  # 1.5 s 씀
    # 목표 쪽으로 0.10 m 간다(진짜 진행)
    for k in range(10):
        t = 6.7 + 0.1 * k
        fsm.see_guard(t, "idle")
        fsm.heartbeat(t)
        fsm.tick(t, (STOP[0] + 0.01 * (k + 1), 0.30, 0.0), DRIVING, no_obstacle)
    here = (STOP[0] + 0.10, 0.30, 0.0)
    _, first = stand(fsm, 7.7, 9.6, guard=between(7.7, 9.6), pose=here)
    assert first is None  # 새 구간이라 다시 2 s까지 봐준다


# ---- Nav2 목표: blocked_after_s 막힘 보고 ----
def test_a_guard_stop_does_not_report_the_nav_goal_blocked():
    fsm = ready(local_yield=False, blocked_after_s=5.0)
    drive(fsm)
    stand(fsm, 5.1, 12.0, guard=between(5.1, 12.0))
    assert fsm.state() == MOVING
    stand(fsm, 12.1, 18.0)
    assert fsm.state() == BLOCKED


# ---- 고정 경로(Move): 1 s 서 있음 + 앞 물체 -> 양보 · 자가 복구 ----
P3, P4, P5 = (0.35, 1.55), (0.35, 1.95), (0.80, 2.05)
NORTH = math.pi / 2
STUCK = (0.35, 1.93, NORTH)


def move(fsm):
    yaw = math.atan2(P5[1] - P4[1], P5[0] - P4[0])
    return fsm.move("g1", 0.0, "P-5", (*P5, yaw), [P3, P4, P5], (*P3, NORTH))


def ready_move(**params):
    fsm = PodeFsm(FsmParams(**params), robot_id="pode1")
    fsm.tick(0.0, (*P3, NORTH), STILL, no_obstacle)
    move(fsm)
    return fsm


@pytest.mark.parametrize("local_yield", [True, False])
def test_a_guard_stop_on_a_fixed_path_starts_no_yield_or_backup(local_yield):
    fsm = ready_move(local_yield=local_yield)
    cmds, first = stand(fsm, 1.0, 4.0, guard=between(1.0, 4.0), pose=STUCK, seen=obstacle)
    assert first is None and not [c for c in cmds if isinstance(c, BackUp)]
    assert fsm.state() == MOVING
    _, first = stand(fsm, 4.1, 6.0, pose=STUCK, seen=obstacle)
    assert first is not None  # 가드가 끝나면 원래 규칙


def test_without_the_guard_a_fixed_path_stand_yields_after_1_s():
    fsm = ready_move()
    _, first = stand(fsm, 1.0, 3.0, pose=STUCK, seen=obstacle)
    assert first == pytest.approx(2.0)


def test_a_fixed_path_guard_longer_than_the_cap_yields():
    fsm = ready_move(closing_guard_excuse_s=2.0)
    _, first = stand(fsm, 1.0, 6.0, guard=between(1.0, 6.0), pose=STUCK, seen=obstacle)
    assert first == pytest.approx(4.0)
    assert "GUARD_EXCUSE limit" in fsm.take_guard_logs()



# ---- 리뷰 반영: 양보 대기 시계 · 옆으로 간 진행 · 회전 창 ----
def test_a_guard_stop_pauses_a_running_nav_goal_yield_wait():
    from pode_fsm.local_yield import WAIT
    from pode_fsm.nav_goal import CancelNavGoal
    fsm = ready()
    drive(fsm)
    _, first = stand(fsm, 5.1, 6.1)
    assert first == pytest.approx(6.0) and fsm.local_yield_step() == WAIT
    cmds, _ = stand(fsm, 6.2, 12.0, guard=between(6.2, 12.0))
    assert fsm.state() == RECOVERING and fsm.local_yield_step() == WAIT
    assert not [c for c in cmds if isinstance(c, (BackUp, CancelNavGoal))]


def test_moving_sideways_5_cm_is_real_progress_for_a_nav_goal():
    fsm = ready(closing_guard_excuse_s=2.0)
    drive(fsm)
    stand(fsm, 5.1, 6.6, guard=between(5.1, 6.6))  # 1.5 s 씀
    for k in range(10):  # 목표와 직각으로 0.10 m
        t = 6.7 + 0.1 * k
        fsm.see_guard(t, "idle")
        fsm.heartbeat(t)
        fsm.tick(t, (STOP[0], 0.30 + 0.01 * (k + 1), 0.0), DRIVING, no_obstacle)
    _, first = stand(fsm, 7.7, 9.6, guard=between(7.7, 9.6), pose=(STOP[0], 0.40, 0.0))
    assert first is None


def test_resending_the_nav_goal_without_moving_5_cm_keeps_the_episode():
    fsm = ready(closing_guard_excuse_s=2.0)
    drive(fsm)
    stand(fsm, 5.1, 6.6, guard=between(5.1, 6.6))  # 1.5 s 씀
    here = (STOP[0] + 0.01, 0.30, 0.0)  # 1 cm만 움직인 자리에서 같은 goal을 다시 보낸다
    fsm._goals.send(fsm._active, 6.7, here)
    _, first = stand(fsm, 6.7, 12.0, guard=between(6.7, 12.0), pose=here)
    # 다시 보냄이 정체 시계를 6.7 s로 되돌린다. 남은 0.5 s 가운데 그 tick의 0.1 s는 시계를 now 너머로 밀지 못해
    # 0.4 s만 늦춘 뒤 원래 1 s 규칙. 새 구간으로 잘못 보면 2 s를 다시 봐줘 9.6 s
    assert first == pytest.approx(8.1)


def test_moving_5_cm_from_the_episode_start_after_a_resend_is_real_progress():
    fsm = ready(closing_guard_excuse_s=2.0)
    drive(fsm)
    stand(fsm, 5.1, 6.6, guard=between(5.1, 6.6))  # 1.5 s 씀
    fsm._goals.send(fsm._active, 6.7, (STOP[0] + 0.04, 0.30, 0.0))  # 4 cm 자리에서 다시 보냄
    here = (STOP[0] + 0.06, 0.30, 0.0)  # 구간 시작에서 6 cm, 다시 보낸 기준 자리에서는 2 cm
    fsm.see_guard(6.8, "idle")
    fsm.heartbeat(6.8)
    fsm.tick(6.8, here, DRIVING, no_obstacle)
    _, first = stand(fsm, 6.9, 9.5, guard=between(6.9, 9.5), pose=here)
    assert first is None  # 새 구간이라 다시 2 s까지 봐준다(이어 세면 8.2 s쯤 양보)


def test_a_nav_goal_not_sent_yet_counts_the_move_from_where_its_episode_opened():
    fsm = ready(closing_guard_excuse_s=2.0)
    drive(fsm)
    g = fsm._active
    g.anchor = None  # 아직 보내지 않은 goal(앞 주행의 끝을 기다리는 동안)
    fsm._guard_goal = None  # 이 goal의 구간을 지금 연다
    a, b, t = (STOP[0], 0.30, 0.0), (STOP[0] + 0.06, 0.30, 0.0), 6.0
    for _ in range(15):  # A에서 1.5 s 막힘
        fsm.see_guard(t, "stop")
        fsm._guard_excuse(t, g, a)
        t = round(t + 0.1, 6)
    fsm._goals.send(g, t, b)  # 6 cm 옮긴 B에서 처음 보낸다
    fsm.see_guard(t, "stop")
    fsm._guard_excuse(t, g, b)
    assert fsm._guard_used < 0.2  # A에서 연 구간은 끝나고 B에서 새로 센다


def test_the_guard_does_not_stretch_the_turn_window():
    fsm = ready()
    drive(fsm)
    g = fsm._active
    g.turn_from = 5.0
    stand(fsm, 5.1, 7.0, guard=between(5.1, 7.0))
    assert g.turn_from == 5.0
