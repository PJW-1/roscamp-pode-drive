"""사람 대응표로 피하기(person_dodge)를 상태 기계에 이은 것. ROS 없이 돌고 시각은 초로 준다."""
import math
from types import SimpleNamespace as NS

import dodge_scenes as ds
import numpy as np
import pytest
from pode_fsm.backup import BackUp, CancelBackUp
from pode_fsm.commands import CancelNav, Drive, LimitSpeed, SendPath
from pode_fsm.core import BLOCKED, MOVING, RECOVERING, Finish, FsmParams, PodeFsm
from pode_fsm.dodge_moves import DodgeParams
from pode_fsm.local_yield import Peer
from pode_fsm.nav_goal import MODE_NAV_GOAL, CancelNavGoal, SendNavGoal
from pode_fsm.order_fsm import OrderFsm
from pode_fsm.order_queue import OrderGoal, Seg
from pode_fsm.person_band import WHEELS
from pode_fsm.person_pilot import Answer, PersonPilot
from pode_fsm.person_table import TURN_M, TableCfg, box_gap
from pode_fsm.person_watch import PersonParams, Seen

START, END = (0.55, 0.58), (1.75, 0.58)
POSE, WHO = (0.60, 0.58, 0.0), (0.95, 0.58)
STILL, DRIVING = (0.0, 0.0), (0.12, 0.0)
LEGS = ["", MODE_NAV_GOAL]


def clear(_points):
    return False


class Script:
    """규칙 대역: 시험이 정한 답을 낸다."""

    def __init__(self, mode="go", v=0.12, w=0.0, **more):
        self.cap, self.free, self.resets, self.paths = 0.12, True, 0, []
        self.table = NS(cfg=NS(slow_frac=0.5), reset=self._reset)
        self.say(mode, v, w, **more)

    def say(self, mode, v=0.0, w=0.0, engaged=False, person=WHO, guess=False, began=1.0):
        self.answer = Answer(v, w, mode, mode == "help", engaged, person, guess=guess, began=began)

    def _reset(self):
        self.resets += 1

    def set_path(self, points, new=True, near=False):
        self.paths.append((list(points), new))

    def pace(self, dt):
        self.dt = dt

    def step(self, t, odom, pose):
        return self.answer

    def clear_ahead(self, pose, v, w):
        return self.free


def make(cls=PodeFsm, on=True, fsm=None, pilot=None, **kw):
    f = cls(FsmParams(**{"heartbeat_timeout_s": 0.0, "local_yield": False, **(fsm or {})}), person=PersonParams(enabled=True),
            dodge=DodgeParams(enabled=on), **kw)
    f.pilot = pilot or Script()
    f.tick(0.0, POSE, STILL, clear)
    return f


def go(f, mode="", t=0.0):
    cmds = f.move("g", t, "T", (*END, 0.0), [START, END], POSE, mode=mode)
    f.nav_path([START, END])
    return cmds


def run(f, t0, t1, speed=DRIVING, scan=0.0, obstacle=clear, pose=POSE):
    """scan: 스텝마다 온 스캔이 찍힌 지 지난 시간. None이면 스캔이 없다."""
    out = []
    for i in range(round((t1 - t0) / 0.05) + 1):
        t = t0 + i * 0.05
        f.dodge_input(100.0 + t, (0.0, 0.0, 0.0), scan)
        out += f.tick(t, pose, speed, obstacle)
    return out


def kinds(cmds, *types):
    return [c for c in cmds if isinstance(c, types)]


def sent(cmds):
    return kinds(cmds, SendPath, SendNavGoal)


def driving(mode="", answer="stop", **kw):
    """0.5 s에 규칙이 끼어든 상태."""
    f = make(**kw)
    seq = sent(go(f, mode))[-1].seq
    run(f, 0.05, 0.4)
    f.pilot.say(answer, {"back": -0.10}.get(answer, 0.0))
    cmds = run(f, 0.5, 0.5)
    assert len(kinds(cmds, CancelNav, CancelNavGoal)) == 1 and not sent(cmds)
    # 멈춘 Nav2 동작의 취소 결과가 늦게 와도 목표는 이어진다
    assert (f.nav_goal_result(seq, "canceled", 0.52, POSE) if mode else f.nav_result(seq, "canceled", 0.52, POSE, clear)) == []
    return f


# ---- 끼어들기와 돌려주기 ----
@pytest.mark.parametrize("mode", LEGS)
def test_nav2_drives_while_the_rule_has_nothing_to_say(mode):
    f = make()
    go(f, mode)
    assert not kinds(run(f, 0.05, 1.0), Drive, CancelNav, CancelNavGoal)
    assert f.state() == MOVING and f.local_yield_step() == ""


@pytest.mark.parametrize("mode", LEGS)
def test_it_stands_for_a_person_and_nav2_goes_on_after_the_way_is_clear(mode):
    f = driving(mode)
    assert f.state() == RECOVERING and f.local_yield_step() == "wait" and f.person_obstacle() == (*WHO, "person")
    out = run(f, 0.55, 1.5, STILL)
    assert [round(c.v, 3) for c in kinds(out, Drive)][-1] == 0.0 and not sent(out)
    f.pilot.say("go", 0.12)
    out = run(f, 1.55, 2.0, STILL)  # 0.5초 동안은 규칙이 길을 따라간다
    assert kinds(out, Drive)[-1].v == pytest.approx(0.12) and not sent(out) and f.local_yield_step() == "retry"
    out = run(f, 2.05, 2.1)
    assert len(sent(out)) == 1 and kinds(out, Drive)[-1] == Drive(0.0, 0.0)
    assert f.state() == MOVING and not kinds(run(f, 2.15, 3.0), Drive)


@pytest.mark.parametrize("mode", LEGS)
def test_it_backs_away_within_the_change_limit(mode):
    f = driving(mode, "back")
    v = [c.v for c in kinds(run(f, 0.55, 0.8), Drive)]
    assert v[-1] == pytest.approx(-0.10) and max(abs(a - b) for a, b in zip(v, v[1:], strict=False)) <= 2.0 * 0.05 + 1e-9
    assert f.local_yield_step() == "backup" and f.state() == RECOVERING


@pytest.mark.parametrize("mode", LEGS)
def test_a_person_who_stays_is_handed_over_once_and_not_counted_again(mode):
    f = driving(mode)
    f.pilot.say("help")
    run(f, 0.55, 0.8, STILL)
    assert f.state() == RECOVERING and f.local_yield_step() == "wait"
    run(f, 0.85, 0.95, STILL)
    assert f.state() == BLOCKED and f.local_yield_step() == "handover" and f.person_obstacle() == (*WHO, "person")
    assert sum("handover" in line for line in f.take_person_logs()) == 1
    f.pilot.say("back", -0.10)  # 넘긴 뒤에도 다가오면 물러난다
    run(f, 1.0, 1.0, STILL)
    assert f.state() == RECOVERING and f.local_yield_step() == "backup"


def test_a_short_help_is_not_handed_over():
    f = driving()
    for k in range(6):
        f.pilot.say("help" if k % 2 else "stop")
        run(f, 0.55 + k * 0.2, 0.70 + k * 0.2, STILL)
        assert f.state() == RECOVERING


def test_slowing_only_lowers_the_nav2_limit():
    f = make()
    go(f)
    f.pilot.say("slow", 0.06)
    out = run(f, 0.05, 0.5)
    assert [c.mps for c in kinds(out, LimitSpeed)] == [0.06] and not kinds(out, Drive, CancelNav)
    f.pilot.say("go", 0.12)
    assert [c.mps for c in kinds(run(f, 0.55, 0.8), LimitSpeed)] == [0.0]


# ---- 띠를 지나는 동안과 길 위의 상자 ----
def test_the_rule_drives_through_the_band_and_not_into_a_box():
    f = make()
    go(f)
    f.pilot.say("go", 0.12, engaged=True)
    f.pilot.free = False
    assert not kinds(run(f, 0.05, 0.3), Drive, CancelNav)  # 앞에 지도에 없는 것이 있으면 Nav2가 비켜 간다
    f.pilot.free = True
    assert kinds(run(f, 0.35, 0.6), Drive)[-1].v == pytest.approx(0.12) and f.local_yield_step() == "retry"
    f.pilot.free = False
    out = run(f, 0.65, 0.65)
    assert len(sent(out)) == 1 and kinds(out, Drive)[-1] == Drive(0.0, 0.0)


@pytest.mark.parametrize("mode", LEGS)
def test_the_end_of_the_way_is_left_to_nav2(mode):
    f = make()
    go(f, mode)
    f.pilot.say("go", 0.12, engaged=True)
    here = (END[0] - 0.10, END[1], 0.0)
    assert not kinds(run(f, 0.05, 0.3, pose=here), Drive)
    f.pilot.say("stop")
    assert kinds(run(f, 0.35, 0.4, pose=here), Drive)  # 사람 앞에 서는 것은 끝에서도 한다


# ---- 목표가 끝나거나 바뀜 ----
@pytest.mark.parametrize("mode", LEGS)
@pytest.mark.parametrize("end", ["cancel", "estop", "fault", "lost pose", "wrong pose", "heartbeat"])
def test_the_wheels_are_stopped_when_the_goal_ends(mode, end):
    f = driving(mode, "back", fsm={"heartbeat_timeout_s": 2.0} if end == "heartbeat" else None)
    run(f, 0.55, 0.8)
    out = {"cancel": lambda: f.cancel("g", 0.9), "estop": lambda: f.estop(True, 0.9), "fault": lambda: f.fault(True, 0.9),
           "wrong pose": lambda: f.set_pose_lost(True, 0.9),
           "lost pose": lambda: f.tick(0.9, None, DRIVING, clear), "heartbeat": lambda: f.tick(3.0, POSE, DRIVING, clear)}[end]()
    assert Drive(0.0, 0.0) in out and len(kinds(out, Finish)) == 1
    assert not kinds(run(f, 3.1, 3.3), Drive) and f.local_yield_step() == ""


def test_a_new_goal_keeps_what_the_rule_knows():
    f = driving()
    out = go(f, "", 0.9)
    assert Drive(0.0, 0.0) in out and f.pilot.resets == 1  # 처음 한 번뿐
    run(f, 0.95, 1.0)
    assert f.pilot.resets == 1 and all(new is False for _, new in f.pilot.paths) and f.state() == RECOVERING
    f.cancel("g", 1.1)
    go(f, "", 9.0)
    run(f, 9.0, 9.1)
    assert f.pilot.resets == 2  # 5초 넘게 쉬었으면 처음부터


def test_a_scan_taken_long_ago_does_not_count_as_a_new_one():
    f = make()
    go(f)
    f.pilot.say("stop")
    out = run(f, 0.05, 1.0, scan=0.7)  # 스캔은 계속 오지만 모두 0.7초 전에 찍힌 것
    assert not kinds(out, Drive) and f._drive is None and not f._dodge_live
    assert kinds(run(f, 1.05, 1.1, scan=0.2), Drive)
    run(f, 1.15, 1.9, scan=0.7)
    assert f._drive is None


def test_the_age_of_a_scan_is_counted_on_the_clock_that_stamped_it():
    f = make()
    go(f)
    f.pilot.say("stop")
    run(f, 0.05, 0.2)
    for i in range(1, 9):  # 시뮬이 실시간의 두 배로 간다: 0.4초 사이에 스캔 시계는 0.8초
        f.dodge_input(100.2 + 0.1 * i, (0.0, 0.0, 0.0), None)
        f.tick(0.2 + 0.05 * i, POSE, STILL, clear)
    assert f._drive is None


# ---- 다른 감시보다 먼저 ----
def test_it_takes_over_from_waiting_for_a_robot():
    f = make(OrderFsm, fsm={"early_yield": True}, robot_id="pode3")
    go(f)
    for i in range(30):
        f.see_peers(0.05 * i, [Peer("pode1", 1.15 - 0.004 * i, 0.58, 5), Peer("pode3", *POSE[:2], 1, True)])
        run(f, 0.05 * i, 0.05 * i)
    assert f._peer_hold is not None and f.local_yield_step() == "wait"
    f.pilot.say("back", -0.10)
    out = run(f, 1.55, 1.6)
    assert kinds(out, Drive) and f._peer_hold is None and f.local_yield_step() == "backup"


def test_it_takes_over_from_a_running_backup():
    f = make(fsm={"recovery_attempts": 2, "block_report_s": 0.2})
    go(f)
    f._active.s = 0.4
    pose = (START[0] + 0.4, *POSE[1:])
    out = run(f, 0.05, 0.6, STILL, obstacle=lambda _p: True, pose=pose)
    assert kinds(out, BackUp)
    f.pilot.say("side", -0.05, 1.0)
    out = run(f, 0.65, 0.7, STILL, obstacle=lambda _p: True, pose=pose)
    assert kinds(out, CancelBackUp) and kinds(out, Drive) and f._recovery is None
    assert f.backup_result(1, "canceled", 0.75, POSE) == []


def test_the_order_does_not_move_on_while_the_rule_drives():
    f = make(OrderFsm)
    seg = [Seg(k, MODE_NAV_GOAL, "", (), (x, 0.58, 0.0), f"N{k}", ()) for k, x in ((1, 0.65), (2, 1.75))]
    f.move("g", 0.0, "", (0.0, 0.0, 0.0), [], POSE, order=OrderGoal("o", 0, "", tuple(seg), ()))
    f.nav_path([START, (0.65, 0.58)])
    f.pilot.say("stop")
    run(f, 0.05, 0.5, STILL)
    assert f.order_feedback()[0] == 0 and f.current_goal() == "N1"
    f.pilot.say("go", 0.12)
    run(f, 0.55, 0.65, STILL)
    assert f.current_goal() == "N2"


@pytest.mark.parametrize("dodging", [True, False])
def test_an_order_with_the_finish_policy_stops_when_contact_is_lost_while_dodging(dodging):
    """통신이 끊겨도 받은 주문은 마치는 설정이라도, 사람 앞에서는 지금처럼 멈춘다(관제가 길을 다시 정해 줄 수 없다)."""
    f = make(OrderFsm, fsm={"heartbeat_timeout_s": 2.0, "comm_loss_policy": "base_end"})
    seg = [Seg(1, MODE_NAV_GOAL, "", (), (*END, 0.0), "N1", ())]
    f.move("g", 0.0, "", (0.0, 0.0, 0.0), [], POSE, order=OrderGoal("o", 0, "", tuple(seg), ()))
    f.nav_path([START, END])
    f.pilot.say("stop" if dodging else "go", 0.0 if dodging else 0.12)
    run(f, 0.05, 0.5)
    assert bool(kinds(run(f, 0.55, 2.5), Finish)) is dodging


# ---- 스캔이 끊기면 예전 3초 서기로 ----
@pytest.mark.parametrize("mode", LEGS)
def test_without_scans_the_old_wait_is_used(mode):
    f = driving(mode)
    out = run(f, 0.55, 1.2, STILL, scan=None)
    assert Drive(0.0, 0.0) in out and len(sent(out)) == 1
    f.see(1.25, [Seen("person", *WHO)])
    run(f, 1.25, 1.25, scan=None)
    assert f.state() == BLOCKED and f.local_yield_step() == ""


def test_a_person_only_the_lidar_saw_is_written_down_once():
    f = make()
    go(f)
    f.pilot.say("stop", guess=True)
    run(f, 0.05, 0.5)
    assert f.take_person_logs() == ["PERSON_MOVER at=(0.95,0.58)", "PERSON_DODGE on mode=stop person=(0.95,0.58) by=lidar"]
    f.pilot.say("back", -0.1)  # 카메라도 사람이라고 했다
    run(f, 0.55, 0.6)
    assert f.take_person_logs() == ["PERSON_DODGE mode=back person=(0.95,0.58)"]
    f.pilot.say("back", -0.1, guess=True)  # 같은 추적이다: 다시 세지 않는다
    run(f, 0.65, 0.7)
    assert f.take_person_logs() == []
    f.pilot.say("back", -0.1, guess=True, began=5.0)  # 놓친 뒤 새로 잡았다(그 사이를 못 봤어도 센다)
    run(f, 0.75, 0.8)
    assert f.take_person_logs() == ["PERSON_MOVER at=(0.95,0.58)"]


def test_the_old_wait_does_not_start_while_the_rule_works():
    f = make()
    go(f)
    for i in range(20):
        f.see(0.05 * i, [Seen("person", *WHO)])
        assert not kinds(run(f, 0.05 * i, 0.05 * i), CancelNav)


def test_off_is_the_old_wait():
    f = make(on=False)
    go(f)
    f.pilot.say("back", -0.1)
    f.see(0.1, [Seen("person", *WHO)])
    out = run(f, 0.1, 0.1)
    assert kinds(out, CancelNav) and not kinds(out, Drive) and f.state() == BLOCKED and f.local_yield_step() == ""


# ---- 진짜 규칙으로 닫은 고리: Nav2 대역은 길을 0.12 m/s로 따라간다 ----
def drive(person, seconds, path=(START, END), mode="", again=None):
    body = TableCfg(wheels=WHEELS, turn_m=TURN_M)  # 로봇이 쓰는 값
    f = make(pilot=PersonPilot(ds.BOXES, 0.05, 0.12, body))
    pose, cmd, nav, log = (*START, 0.0), (0.0, 0.0), True, []
    f.move("g", 0.0, "T", (*path[-1], 0.0), list(path), pose, mode=mode)
    f.nav_path(list(path))
    for i in range(round(seconds / 0.05)):
        t, who = i * 0.05, person(i * 0.05)
        if i % 2 == 0:
            r = ds.raycast(np.array(pose[:2]), pose[2] + np.radians(np.arange(-180, 180)), ds.BOXES, who)
            f.pilot.scan(t, pose, pose, r, -math.pi, math.radians(1), (0.0, 0.0, 0.0))
            b = ds.compose(ds.inverse(pose), (*who, 0.0))
            if abs(math.atan2(b[1], b[0])) < 0.54 and math.hypot(*b[:2]) < 1.0:
                f.pilot.det(t, pose, [("person", b[0] * 0.9, b[1] * 0.9)])
        f.dodge_input(t, pose, 0.0 if i % 2 == 0 else None)
        cmds = []
        if again is not None and f.state() == BLOCKED and not any(row[1] == "again" for row in log):
            log.append((t, "again"))
            cmds = f.move("g2", t, "T", (*path[-1], 0.0), list(path), pose, mode=mode)
        cmds += f.tick(t, pose, (abs(cmd[0]), cmd[1]), clear)
        for c in cmds:
            if isinstance(c, (SendPath, SendNavGoal)):
                nav = True
            elif isinstance(c, (CancelNav, CancelNavGoal)):
                nav = False
            elif isinstance(c, Drive):
                cmd = (c.v, c.w)
        if nav:
            cmd = (0.12, max(-1.0, min(1.0, 2.5 * (math.atan2(path[-1][1] - pose[1], 0.3) - pose[2]))))
        pose = (pose[0] + 0.05 * cmd[0] * math.cos(pose[2]), pose[1] + 0.05 * cmd[0] * math.sin(pose[2]), pose[2] + 0.05 * cmd[1])
        gap = float(box_gap(*ds.compose(ds.inverse(pose), (*who, 0.0))[:2], 0.0, 0.0, 0.0, body)) - ds.PERSON_R  # 바퀴까지 본 몸과의 틈
        log.append((t, f.state(), f.local_yield_step(), math.dist(pose[:2], who), pose[0], gap))
        if math.dist(pose[:2], path[-1]) < 0.05:
            break
    return log


@pytest.mark.parametrize("mode", LEGS)
def test_it_gets_past_a_person_pacing_across_the_way(mode):
    log = drive(ds.pacing((1.139, 0.31), (1.139, 0.70), 0.06, 0.3, 1.0), 40.0, mode=mode)
    assert log[-1][4] > 1.65 and min(row[3] for row in log) > 0.09 and min(row[5] for row in log) > 0.005
    assert {row[2] for row in log} >= {"wait", "retry"}


def test_a_standing_person_is_handed_over_three_seconds_after_the_stop():
    log = drive(lambda t: np.array((1.45, 0.58)), 12.0)
    stood = next(t for t, state, *_ in log if state == RECOVERING)
    handed = next(t for t, state, *_ in log if state == BLOCKED)
    assert handed - stood == pytest.approx(3.3, abs=0.2)


def test_the_same_person_is_not_waited_for_again_after_a_new_goal():
    log = drive(lambda t: np.array((1.45, 0.58)), 12.0, again=True)
    k = next(i for i, row in enumerate(log) if row[1] == "again")
    assert next(row[0] for row in log[k + 2:] if row[1] == BLOCKED) - log[k][0] < 1.0
