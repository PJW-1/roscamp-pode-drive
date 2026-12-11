"""12-11 20:08 Gazebo 확인 판 p_leave_rpp 판 1 · v_cut_rpp 판 0의 모양을 순수 시험으로 다시 돈다.

기록: person-model-gz results/2026-12-11/person_model_gz_check_2008/{p_leave_rpp,v_cut_rpp}/trial_N.json
- 사람(반지름 0.04 원기둥)은 (1.00, 0.40)에 서 있다. 전역 코스트맵이 사람을 실어 Nav2 길은 이미 사람을 비켜
  북쪽으로 돈다(x 1.0 근처 y 0.55~0.57, 사람 중심에서 약 0.145 m).
- 서는 판단(Nav2 길에 넓힌 폭 0.27)은 막혔다고, 서 있는 판단(같은 Nav2 길에 0.12)은 트였다고 해서
  PERSON_STOP <-> PERSON_RESUME이 0.5 s마다 번갈았다. v_cut은 비전이 끊긴(첫 선 뒤 1.0 s) 뒤
  PERSON_RESUME ... by=lidar로 다시 가 PERSON_PLAN 없이 Nav2 길로 돌아갔다.
기록에 없는 부분은 아래 가정으로 채운다.
- Nav2 길: 선 자리의 기록 길(네 점마다 하나와 끝점)을 goal을 보낼 때와 그 뒤 0.55 s마다(기록 간격 약 0.58 s) 낸다.
- 로봇은 선 자리에 머문다. 비전: 10 Hz, 기록의 PERSON_STOP at= 자리를 낸다.
- 라이다(로컬 코스트맵 inscribed 이상): 사람 중심 0.12 m 안의 점(12-10 재연과 같은 가정).
"""
import math

import pytest
from pode_fsm.core import FsmParams, PodeFsm
from pode_fsm.geometry import Polyline
from pode_fsm.nav_goal import MODE_NAV_GOAL, CancelNavGoal, SendNavGoal
from pode_fsm.person_moves import PlanPath
from pode_fsm.person_watch import PersonParams, Seen, parse_zones

START, GOAL = (0.20, 0.40), (1.70, 0.40, 0.0)
PERSON = (1.00, 0.40)
PLAN_EVERY_S, LIDAR_R, CUT_AFTER_S = 0.55, 0.12, 1.0
WAIT_S = 3.0

# p_leave_rpp 판 1: 선 때(46.08) 기록 길, 자세, 비전 자리
P_LEAVE_PLAN = [(0.45, 0.4), (0.56, 0.414), (0.648, 0.46), (0.732, 0.498), (0.821, 0.527),
                (0.917, 0.554), (1.013, 0.551), (1.109, 0.53), (1.209, 0.523), (1.309, 0.519),
                (1.409, 0.513), (1.505, 0.488), (1.602, 0.463), (1.7, 0.4)]
P_LEAVE_POSE, P_LEAVE_SEEN = (0.450, 0.400, -0.013), (0.94, 0.40)
# v_cut_rpp 판 0: 선 때(21.376) 기록 길, 자세, 비전 자리
V_CUT_PLAN = [(0.45, 0.45), (0.559, 0.447), (0.659, 0.447), (0.747, 0.492), (0.822, 0.552),
              (0.92, 0.568), (1.016, 0.553), (1.112, 0.53), (1.211, 0.523), (1.311, 0.519),
              (1.411, 0.517), (1.509, 0.501), (1.603, 0.468), (1.7, 0.4)]
V_CUT_POSE, V_CUT_SEEN = (0.450, 0.435, 0.288), (0.95, 0.40)


def replay(plan, pose, seen, straight, cut=False, end_s=6.0, dt=0.05):
    """(로그 [(첫 선 뒤 초, 줄)], 우회 물음 시각(첫 선 뒤) 또는 None)."""
    fsm = PodeFsm(FsmParams(local_yield=False, heartbeat_timeout_s=0.0),
                  person=PersonParams(enabled=True, wait_s=WAIT_S, resume_straight=straight,
                                      zones=parse_zones("HALL:0,0,1.98,0.775")))
    t0 = 1.0
    fsm.tick(t0 - 0.05, pose, (0.12, 0.0), lambda _p: False)
    [send] = [c for c in fsm.move("g", t0 - 0.05, "T", GOAL, [START, GOAL[:2]], pose,
                                  mode=MODE_NAV_GOAL) if isinstance(c, SendNavGoal)]
    fsm.nav_plan(t0 - 0.05, plan)
    state = {"active": True, "seq": send.seq, "cancel_at": None, "stop": None,
             "next": t0 - 0.05 + PLAN_EVERY_S}
    logs, plan_at, t = [], None, t0

    def lidar(points):
        return any(math.dist(q, PERSON) <= LIDAR_R for q in points)

    while t <= t0 + end_s + 1e-9:
        if state["active"] and t >= state["next"] - 1e-9:
            fsm.nav_plan(t, plan)
            state["next"] = t + PLAN_EVERY_S
        if state["cancel_at"] is not None and t >= state["cancel_at"]:
            fsm.nav_goal_result(state["seq"], "canceled", t, pose)
            state["cancel_at"] = None
        vision_on = not cut or state["stop"] is None or t - state["stop"] < CUT_AFTER_S
        if vision_on and round(t / 0.1, 6) % 1 == 0:
            fsm.see(t, [Seen("person", *seen)])
        speed = (0.12, 0.0) if state["active"] else (0.0, 0.0)
        cmds = fsm.tick(t, pose, speed, lidar)
        for line in fsm.take_person_logs():
            if line.startswith("PERSON_STOP ") and state["stop"] is None:
                state["stop"] = t
            logs.append((t, line))
        for c in cmds:
            if isinstance(c, CancelNavGoal):
                state["active"], state["cancel_at"] = False, t + 0.05
            elif isinstance(c, SendNavGoal):
                state["active"], state["seq"] = True, c.seq
                fsm.nav_plan(t, plan)
                state["next"] = t + PLAN_EVERY_S
            elif isinstance(c, PlanPath) and plan_at is None:
                plan_at = t
        if plan_at is not None:
            break
        t = round(t + dt, 6)
    stop = state["stop"]
    assert stop is not None, "never stopped"
    rel = [(round(when - stop, 2), line) for when, line in logs]
    return rel, None if plan_at is None else round(plan_at - stop, 2)


def restops(logs):
    """PERSON_RESUME 뒤에 다시 PERSON_STOP한 횟수(같은 사람 하나뿐인 장면)."""
    n, resumed = 0, False
    for _, line in logs:
        if line.startswith("PERSON_RESUME "):
            resumed = True
        elif line.startswith("PERSON_STOP ") and resumed:
            n, resumed = n + 1, False
    return n


def show(logs, plan_at):
    print("\n" + "\n".join(f"{t:5.2f} {line}" for t, line in logs))
    print(f"PERSON_PLAN at {plan_at}")


@pytest.mark.parametrize("plan,seen", [(P_LEAVE_PLAN, P_LEAVE_SEEN), (V_CUT_PLAN, V_CUT_SEEN)],
                         ids=["p_leave1", "v_cut0"])
def test_the_recorded_nav2_path_bends_about_0_145_m_around_the_person(plan, seen):
    line = Polyline(plan)
    assert line.project(PERSON)[1] == pytest.approx(0.145, abs=0.01)
    assert 0.12 < line.project(seen)[1] < 0.27  # 서는 폭 0.27 안, 서 있는 폭 0.12 밖


def test_p_leave1_shape_flaps_without_resume_straight():
    logs, plan_at = replay(P_LEAVE_PLAN, P_LEAVE_POSE, P_LEAVE_SEEN, straight=False)
    show(logs, plan_at)
    assert restops(logs) >= 5  # 기록처럼 0.5~0.6 s마다 다시 선다
    assert plan_at is None


def test_p_leave1_shape_stands_once_and_asks_after_the_wait_with_resume_straight():
    logs, plan_at = replay(P_LEAVE_PLAN, P_LEAVE_POSE, P_LEAVE_SEEN, straight=True)
    show(logs, plan_at)
    assert restops(logs) <= 1
    assert plan_at == pytest.approx(WAIT_S, abs=0.06)


def test_v_cut0_shape_resumes_on_lidar_without_resume_straight():
    logs, plan_at = replay(V_CUT_PLAN, V_CUT_POSE, V_CUT_SEEN, straight=False, cut=True)
    show(logs, plan_at)
    assert any(t >= CUT_AFTER_S and line.startswith("PERSON_RESUME ")
               and line.endswith(" by=lidar") for t, line in logs)
    assert plan_at is None
    # 라이다가 본 줄은 사람을 비켜 그린 Nav2 길: 사람 0.15 m 안의 점이 없다
    lidar = [line for t, line in logs if line.startswith("PERSON_LIDAR ")]
    assert lidar and " result=clear line=path " in lidar[-1] and " near=0 " in lidar[-1]


def test_v_cut0_shape_keeps_standing_after_the_cut_and_asks_after_the_wait_with_resume_straight():
    logs, plan_at = replay(V_CUT_PLAN, V_CUT_POSE, V_CUT_SEEN, straight=True, cut=True)
    show(logs, plan_at)
    assert restops(logs) <= 1
    assert not any(line.startswith("PERSON_RESUME ") for _, line in logs)
    assert plan_at == pytest.approx(WAIT_S, abs=0.06)  # G10: 사람처럼 서 있다가 wait_s 뒤 PERSON_PLAN
    lidar = [line for t, line in logs if line.startswith("PERSON_LIDAR ")]
    assert lidar and all(" result=blocked line=straight " in line for line in lidar)
    assert all(" blocked_on=straight " in line for line in lidar)  # Nav2 길은 사람을 비켜 트였다
