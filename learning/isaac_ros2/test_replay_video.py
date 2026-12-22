"""replay_video.py: 그릴 시각, 자세, 화면에 적는 말 (그리기는 보지 않는다)."""

import math

import pytest
import replay_video as rv

FAULT = dict(held_at=10.0, placed_at=10.5, spot=(0.606, 0.704, -0.1), told=(0.651, 0.714, -0.1))
ROWS = [(k * 0.03, 0.01 * k, 0.0, 0.0) for k in range(1500)]  # 0 ~ 44.97 s


def agent(**kw):
    return {**dict(stuck_s=10.5, solve_s=10.0, contacts=[], events=[], tools=[
        dict(t=12.0, source="fake", tool="back_up", args="{'distance_m': 0.12}")]), **kw}


def test_the_clip_runs_from_before_the_stop_to_after_the_way_out():
    times = rv.frame_times(ROWS, agent(), 10.0)
    assert times[0] == 4.0 and abs(times[-1] - 28.5) < 0.11 and abs(times[1] - times[0] - 0.1) < 1e-9


def test_pose_is_the_nearest_record():
    assert rv.pose_at(ROWS, 0.0)[0] == 0.0 and rv.pose_at(ROWS, 0.044)[0] == 0.01 and rv.pose_at(ROWS, 99.0)[0] == ROWS[-1][1]


def test_a_solved_run_says_what_was_done_and_by_whom():
    words = [p[2] for p in rv.phases(agent(hand_plan={}), FAULT)]
    assert words == ["달리는 중", "막힘", "뒤로 12 cm", "풀림"]
    said = {p[2]: p[3] for p in rv.phases(agent(hand_plan={}), FAULT)}
    assert "4.6 cm" in said["막힘"] and "사람이 미리" in said["뒤로 12 cm"] and "10.0초" in said["풀림"] and "닿은 곳 없음" in said["풀림"]
    assert "가짜" in rv.phases(agent(), FAULT)[2][3]
    real = [dict(t=12.0, source="llm", tool="wait", args="{}")]
    assert rv.phases(agent(tools=real), FAULT)[2][2:] == ("기다리기", "에이전트가 고른 행동이다")


def test_a_touch_stays_on_the_screen_from_when_it_happened():
    a = agent(contacts=[dict(t=24.0, what="wall_east"), dict(t=13.02, what="shelf_1"), dict(t=13.0, what="shelf_1")])
    assert rv.touched(a, 12.9) == "" and rv.touched(a, 13.1) == "닿음 2번: shelf_1"
    assert rv.touched(a, 30.0) == "닿음 3번: shelf_1, wall_east"
    assert "닿은 곳 2번" in rv.phases(a, FAULT)[-1][3]


def test_a_failed_plan_is_said_only_when_the_record_has_one():
    assert "길을 찾지 못" not in rv.phases(agent(), FAULT)[1][3] and "4.6 cm 틀리게 알려" in rv.phases(agent(), FAULT)[1][3]
    a = agent(events=[dict(t=9.0, code="NAV_ABORTED", detail=""), dict(t=12.1, code="AGENT_TRIGGER", detail="plan_fail: NAV_ABORTED at (0, 0)")])
    assert "1.6초 뒤 관제가 길을 찾지 못했다" in rv.phases(a, FAULT)[1][3]


def test_only_a_judged_run_with_a_placed_robot_is_drawn():
    good = dict(arena="v7", fault=FAULT)
    rv.check(good, agent())
    for made, judged in ((good, None), (dict(good, fault=None), agent()), (dict(good, fault=dict(FAULT, placed_at=None)), agent()),
                         (dict(good, arena="temporary"), agent()), (good, agent(stuck_s=None)), (good, dict(verdict="FAIL"))):
        with pytest.raises(SystemExit):
            rv.check(made, judged)


def test_an_isolated_run_is_not_called_solved():
    a = agent(solve_s=None, tools=[], events=[dict(t=16.6, code="ROBOT_ISOLATED", detail="")])
    last = rv.phases(a, FAULT)[-1]
    assert last[2] == "못 풂" and "6.1초" in last[3] and rv.end_of_story(a) == (16.6, False)
    assert rv.end_of_story(agent(solve_s=None)) == (math.inf, False)
    assert rv.phases(agent(solve_s=None), FAULT)[-1][2] == "뒤로 12 cm"


def test_actions_after_the_way_out_belong_to_another_stop():
    later = [*agent()["tools"], dict(t=40.0, source="fake", tool="relocalize", args="{}")]
    assert [p[2] for p in rv.phases(agent(tools=later), FAULT)][-1] == "풀림"
