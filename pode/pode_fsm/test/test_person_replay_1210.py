"""12-10 Gazebo 여섯째 시도 p_leave_rpp 두 판(G3 실패: 비켰는데 우회)을 순수 시험으로 다시 돈다.

기록: 실행 브랜치 results/2026-12-10/person_model_gz_check_2111/p_leave_rpp/trial_{0,1}.json
(Nav2 길 · 참 자세 · 사람 참 위치 · PERSON_* 로그). 기록에 없는 부분은 아래 가정으로 채운다.
- Nav2: goal을 보낸 때와 그 뒤 1.04 s마다(기록 간격) 길을 낸다. 모양은 기록에서 낸 차례대로, 다 쓰면 마지막을
  되풀이한다. 전역 코스트맵(1 s 늦은 사람 자리)에서 사람이 곧은 줄 옆 0.25 m를 넘으면 곧은 줄을 낸다
  (가정: 기록에 그런 때의 goal 길이 없다).
- 로봇은 선 자리에 머문다(기록: 두 번 선 사이 4 mm). 다시 보낸 뒤 1.0 s 동안 다시 서지 않으면 가던 길을 간 것으로 본다.
- 비전: 10 Hz, 0.1 s 늦은 사람 자리의 로봇 쪽 표면 점(반지름 0.04, 대역 비전과 같음). 라이다는 사람 중심 0.12 m 안.
- 사람: 첫 PERSON_STOP 1.5 s 뒤 북쪽으로 0.15 m/s, y 0.70까지(장면 그대로).
"""
import math

import pytest
from pode_fsm.core import FsmParams, PodeFsm
from pode_fsm.nav_goal import MODE_NAV_GOAL, CancelNavGoal, SendNavGoal
from pode_fsm.person_moves import PlanPath
from pode_fsm.person_watch import PersonParams, Seen, parse_zones

START, GOAL = (0.20, 0.40), (1.70, 0.40, 0.0)
PERSON = (1.00, 0.40)
LEAVE_AFTER_S, LEAVE_MPS, LEAVE_TO_Y = 1.5, 0.15, 0.70
PLAN_EVERY_S = 1.04
COSTMAP_LAG_S, STRAIGHT_OFF_M = 1.0, 0.25
VISION_LAG_S, PERSON_R, LIDAR_R = 0.1, 0.04, 0.12
GO_ON_S = 1.0
T0 = 2.10  # 기록에서 선 때(2.12 · 2.14) 바로 앞, 이 판의 셋째 Nav2 길(2.08)이 막 온 때

# 기록한 Nav2 길(낸 차례, 네 점마다 하나와 끝점). 판 0의 셋째 길만 남쪽으로 돈다
TRIAL0_PLANS = [
    [(0.2, 0.4), (0.309, 0.399), (0.409, 0.397), (0.505, 0.419), (0.603, 0.44), (0.698, 0.468),
     (0.788, 0.492), (0.871, 0.542), (0.97, 0.557), (1.066, 0.551), (1.162, 0.529), (1.261, 0.522),
     (1.361, 0.517), (1.461, 0.514), (1.556, 0.483), (1.65, 0.45), (1.7, 0.4)],
    [(0.3, 0.4), (0.419, 0.399), (0.519, 0.396), (0.614, 0.425), (0.699, 0.475), (0.778, 0.53),
     (0.87, 0.562), (0.968, 0.57), (1.06, 0.538), (1.159, 0.526), (1.259, 0.521), (1.359, 0.516),
     (1.458, 0.503), (1.553, 0.473), (1.65, 0.45), (1.7, 0.4)],
    [(0.45, 0.4), (0.555, 0.364), (0.639, 0.31), (0.712, 0.243), (0.792, 0.188), (0.885, 0.159),
     (0.984, 0.143), (1.079, 0.169), (1.178, 0.161), (1.265, 0.175), (1.355, 0.218), (1.444, 0.264),
     (1.533, 0.31), (1.627, 0.34), (1.7, 0.4)],
    [(0.45, 0.4), (0.568, 0.402), (0.664, 0.425), (0.746, 0.479), (0.817, 0.531), (0.913, 0.555),
     (1.009, 0.552), (1.104, 0.53), (1.204, 0.523), (1.303, 0.518), (1.403, 0.518), (1.503, 0.521),
     (1.6, 0.5), (1.7, 0.4)],
]
TRIAL1_PLANS = [
    [(0.2, 0.4), (0.31, 0.397), (0.405, 0.423), (0.5, 0.454), (0.599, 0.46), (0.698, 0.477),
     (0.776, 0.537), (0.871, 0.563), (0.97, 0.57), (1.061, 0.538), (1.16, 0.525), (1.26, 0.52),
     (1.36, 0.516), (1.459, 0.511), (1.555, 0.481), (1.65, 0.45), (1.7, 0.4)],
    [(0.3, 0.4), (0.409, 0.399), (0.5, 0.439), (0.597, 0.462), (0.695, 0.482), (0.775, 0.54),
     (0.871, 0.564), (0.97, 0.57), (1.061, 0.538), (1.16, 0.525), (1.26, 0.52), (1.36, 0.516),
     (1.459, 0.511), (1.555, 0.481), (1.65, 0.45), (1.7, 0.4)],
    [(0.4, 0.4), (0.51, 0.4), (0.608, 0.41), (0.685, 0.469), (0.771, 0.517), (0.863, 0.546),
     (0.961, 0.563), (1.054, 0.538), (1.152, 0.526), (1.252, 0.521), (1.352, 0.516), (1.452, 0.519),
     (1.551, 0.51), (1.7, 0.4)],
]
# 선 자리의 참 자세(기록 2.5 s)
TRIAL0_POSE = (0.452, 0.403, 0.016)
TRIAL1_POSE = (0.451, 0.422, 0.255)


def replay(plans, pose, end_s=9.0, dt=0.05, straight=False):
    """(로그 [(선 뒤 초, 줄)], 우회 물음 시각 또는 None, 가던 길을 이어 간 시각 또는 None)."""
    fsm = PodeFsm(FsmParams(local_yield=False, heartbeat_timeout_s=0.0),
                  person=PersonParams(enabled=True, zones=parse_zones("HALL:0,0,1.98,0.775"),
                                      resume_straight=straight))
    fsm.tick(T0 - 0.05, pose, (0.12, 0.0), lambda _p: False)
    [send] = [c for c in fsm.move("g", T0 - 0.05, "T", GOAL, [START, GOAL[:2]], pose,
                                  mode=MODE_NAV_GOAL) if isinstance(c, SendNavGoal)]
    fsm.nav_plan(2.08, plans[2])
    state = {"k": 3, "next": 2.08 + PLAN_EVERY_S, "active": True, "seq": send.seq,
             "cancel_at": None, "stop": None, "sent_at": None}
    logs, t = [], T0

    def person_at(when):
        leave = None if state["stop"] is None else state["stop"] + LEAVE_AFTER_S
        if leave is None or when <= leave:
            return PERSON
        return (PERSON[0], min(LEAVE_TO_Y, PERSON[1] + LEAVE_MPS * (when - leave)))

    def publish(now):
        if person_at(now - COSTMAP_LAG_S)[1] - START[1] > STRAIGHT_OFF_M:
            pts = [(pose[0], START[1]), GOAL[:2]]
        else:
            pts = plans[min(state["k"], len(plans) - 1)]
            state["k"] += 1
        fsm.nav_plan(now, pts)
        state["next"] = now + PLAN_EVERY_S

    def lidar(points):
        p = person_at(t)
        return any(math.dist(q, p) <= LIDAR_R for q in points)

    plan_at = went_on = None
    while t <= T0 + end_s + 1e-9:
        if state["active"] and t >= state["next"] - 1e-9:
            publish(t)
        if state["cancel_at"] is not None and t >= state["cancel_at"]:
            fsm.nav_goal_result(state["seq"], "canceled", t, pose)
            state["cancel_at"] = None
        if round(t / 0.1, 6) % 1 == 0:
            p = person_at(t - VISION_LAG_S)
            d = math.dist(p, pose[:2])
            fsm.see(t, [Seen("person", p[0] - PERSON_R * (p[0] - pose[0]) / d,
                             p[1] - PERSON_R * (p[1] - pose[1]) / d)])
        speed = (0.12, 0.0) if state["active"] else (0.0, 0.0)
        cmds = fsm.tick(t, pose, speed, lidar)
        for line in fsm.take_person_logs():
            if line.startswith("PERSON_STOP ") and state["stop"] is None:
                state["stop"] = t
            logs.append((t, line))
        for c in cmds:
            if isinstance(c, CancelNavGoal):
                state["active"], state["cancel_at"], state["sent_at"] = False, t + 0.05, None
            elif isinstance(c, SendNavGoal):
                state["active"], state["seq"], state["sent_at"] = True, c.seq, t
                publish(t)
            elif isinstance(c, PlanPath) and plan_at is None:
                plan_at = t
        if plan_at is not None:
            break
        if state["sent_at"] is not None and t - state["sent_at"] >= GO_ON_S:
            went_on = state["sent_at"]
            break
        t = round(t + dt, 6)
    stop = state["stop"] or T0
    rel = [(round(when - stop, 2), line) for when, line in logs]
    return (rel, None if plan_at is None else round(plan_at - stop, 2),
            None if went_on is None else round(went_on - stop, 2))


# 판 1은 결정 1만으로 풀리지 않는다: 선 길(북쪽으로 돈 Nav2 길, x 0.96에서 y 0.563)에서 다 비킨 사람의
# 감지 점(y 약 0.682)까지가 0.119 m로 corridor_m 0.12 안이라, 미룸 상한 뒤 우회를 묻는다(12-11 보고)
TRIAL1_STILL_ASKS = pytest.mark.xfail(strict=True, reason="decision 1 alone: the person ends 0.119 m "
                                      "from the bent Nav2 path the robot stopped on")


@pytest.mark.parametrize("plans,pose", [(TRIAL0_PLANS, TRIAL0_POSE),
                                        pytest.param(TRIAL1_PLANS, TRIAL1_POSE,
                                                     marks=TRIAL1_STILL_ASKS)],
                         ids=["trial0", "trial1"])
def test_replayed_12_10_p_leave_goes_on_without_a_detour_question(plans, pose):
    logs, plan_at, went_on = replay(plans, pose)
    print("\n" + "\n".join(f"{t:5.2f} {line}" for t, line in logs))
    print(f"PERSON_PLAN at {plan_at}, went on at {went_on}")
    assert plan_at is None, f"PERSON_PLAN {plan_at} s after the first stop"
    assert went_on is not None, "never went on"


def test_replayed_12_10_trial1_asks_the_detour_only_after_the_leaving_cap():
    logs, plan_at, _ = replay(TRIAL1_PLANS, TRIAL1_POSE)
    stops = [t for t, line in logs if line.startswith("PERSON_STOP ")]
    defers = [t for t, line in logs if line.startswith("PERSON_DEFER ")]
    assert defers == [pytest.approx(stops[-1] + 3.0)]  # wait_s 끝에 멀어지는 사람이라 미룸
    assert plan_at == pytest.approx(defers[0] + 2.0)  # leave_defer_s 2.0 뒤에야 묻는다


# 사용자 12-11 22:00 결정(person_resume_straight): 서 있는 동안은 선 자리 → 다리 목표 곧은 줄에서 본다
# 판 1도 우회 없이 간다. 다만 사람이 비킨 뒤 다시 간 직후 아직 북쪽으로 도는 기록 Nav2 길(넓힌 폭 0.27)에
# 사람이 들어 세 번 다시 섰다가 간다(재연 가정: Nav2 길은 1 s 늦은 사람이 0.25 m 넘게 비켜야 곧아짐)
@pytest.mark.parametrize("plans,pose", [(TRIAL0_PLANS, TRIAL0_POSE), (TRIAL1_PLANS, TRIAL1_POSE)],
                         ids=["trial0", "trial1"])
def test_replayed_12_10_p_leave_goes_on_without_a_detour_question_with_resume_straight(plans, pose):
    logs, plan_at, went_on = replay(plans, pose, straight=True)
    print("\n" + "\n".join(f"{t:5.2f} {line}" for t, line in logs))
    print(f"PERSON_PLAN at {plan_at}, went on at {went_on}")
    assert plan_at is None, f"PERSON_PLAN {plan_at} s after the first stop"
    assert went_on is not None, "never went on"
