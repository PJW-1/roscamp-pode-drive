"""같은 청소 다리에서 쓸기 검사 BLOCKED가 이어지면 건너뛰기(clean_swept_skip_after, 사용자 결정 12-12 02:40).

회전 안전 3회차(12-11)에서 청소 로봇이 집으로 돌아가는 Nav2 다리(back_nav, 목표 clean_start)의 출발 자리에서
쓸기 검사로 서고(why=swept) 관제가 같은 다리를 끝없이 다시 보냈다. 로봇은 그때 RobotState.detail에
`ROTATE_SWEPT leg=<다리>`를 싣는다. 관제는 같은 다리에서 그런 BLOCKED가 N번 이어지면 그 다리를 건너뛰고
다음 다리로 가며 CLEAN_LEG_SKIP 사건을 남긴다. 기본 0 = 끔(지금 그대로 다시 보냄).
"""
from __future__ import annotations

from dataclasses import replace

import pytest

from fleet_core.common.params import load_params
from fleet_core.traffic.zone.cleaning import BACK, BACK_NAV, LINES, OUT
from test_zone_cleaning import CLEANER_NAME, World

SWEPT = "ROTATE_SWEPT leg=clean_start"


class SweptWorld(World):
    """상태 보고에 detail을 실을 수 있는 세계."""

    def __init__(self, starts=None, params=None):
        super().__init__(starts, params)
        self.detail = ""

    def report(self, name=CLEANER_NAME, obstacle=None):
        x, y = self.pos[name]
        detail = self.detail if name == CLEANER_NAME and self.state[name] == "BLOCKED" else ""
        self.t.on_robot_state(name, x, y, 0.0, self.state[name], obstacle=obstacle, detail=detail)


def _world(after=0):
    return SweptWorld(params=replace(load_params(), clean_swept_skip_after=after))


def _to_back_nav(w):
    """줄을 모두 쓴 뒤 집으로 돌아가는 길이 막혀 back_nav 다리를 보낸 상태로 만든다."""
    k, a, b, line = w.to_line()
    w.job.queue, w.job.waiting = [], []
    w.job.edge_lap = w.job.lap  # 가장자리는 이미 돌았다
    w.job.back_nav = True
    w.pos[CLEANER_NAME] = b
    w.finish(line.goal_id)
    w.step()
    assert w.job.leg.kind == BACK_NAV
    return w.moves()[-1]


def _block_until_resent(w, detail, wait_s=None):
    """BLOCKED로 서서 관제가 거두고 다음 다리를 보낼 때까지 돌린다. 새로 보낸 MoveCmd를 돌려준다."""
    w.detail = detail
    w.state[CLEANER_NAME] = "BLOCKED"
    n = len(w.moves())
    limit = wait_s or (w.params.clean_blocked_s + w.params.move_retry_wait_s + 2.0)
    for _ in range(round(limit / 0.1)):
        w.step()
        if w.t._cleaners[CLEANER_NAME].goal_id is None:
            w.state[CLEANER_NAME] = "IDLE"
        if len(w.moves()) > n:
            break
    assert len(w.moves()) > n, "no new leg was sent"
    w.state[CLEANER_NAME] = "MOVING"
    return w.moves()[-1]


def _skips(w):
    return w.events("CLEAN_LEG_SKIP")


def test_off_by_default_a_swept_back_nav_leg_is_sent_again_and_again():
    w = _world()
    assert load_params().clean_swept_skip_after == 0
    first = _to_back_nav(w)
    for _ in range(5):
        cmd = _block_until_resent(w, SWEPT)
        assert cmd.target_id == first.target_id == "clean_start" and cmd.mode == "nav_goal"
        assert w.job.leg.kind == BACK_NAV
    assert not _skips(w)


def test_three_swept_blocks_in_a_row_skip_the_back_nav_leg_to_the_fixed_way_home():
    w = _world(3)
    _to_back_nav(w)
    for _ in range(2):
        cmd = _block_until_resent(w, SWEPT)
        assert w.job.leg.kind == BACK_NAV and cmd.mode == "nav_goal"
        assert not _skips(w)
    cmd = _block_until_resent(w, SWEPT)
    assert w.job.leg.kind == BACK and cmd.mode != "nav_goal"
    (skip,) = _skips(w)
    assert skip.level == "WARN" and skip.robot == CLEANER_NAME
    assert "back_nav to clean_start" in skip.detail and "3 swept blocks in a row" in skip.detail


def test_blocks_without_the_swept_detail_do_not_count():
    w = _world(3)
    _to_back_nav(w)
    for _ in range(5):
        _block_until_resent(w, "")
        assert w.job.leg.kind == BACK_NAV
    assert not _skips(w)


def test_a_plain_block_between_swept_blocks_starts_the_count_again():
    w = _world(3)
    _to_back_nav(w)
    for detail in (SWEPT, SWEPT, "", SWEPT, SWEPT):
        _block_until_resent(w, detail)
        assert w.job.leg.kind == BACK_NAV
    assert not _skips(w)
    _block_until_resent(w, SWEPT)
    assert w.job.leg.kind == BACK and len(_skips(w)) == 1


def test_a_swept_detail_naming_another_leg_does_not_count():
    w = _world(3)
    _to_back_nav(w)
    for _ in range(4):
        _block_until_resent(w, "ROTATE_SWEPT leg=clean_line_3")
        assert w.job.leg.kind == BACK_NAV
    assert not _skips(w)


def test_three_swept_blocks_on_the_out_leg_skip_to_the_lines():
    w = _world(3)
    w.step()
    out = w.moves()[-1]
    assert w.job.stage == OUT and out.target_id == "clean_start"
    w.state[CLEANER_NAME] = "MOVING"
    for _ in range(2):
        cmd = _block_until_resent(w, SWEPT)
        assert w.job.stage == OUT and cmd.target_id == "clean_start"
    cmd = _block_until_resent(w, SWEPT)
    assert w.job.stage == LINES and cmd.target_id.startswith("clean_line_")
    (skip,) = _skips(w)
    assert "out to clean_start" in skip.detail


@pytest.mark.parametrize("after", [1, 2, 3, 5])
def test_the_count_follows_the_setting(after):
    w = _world(after)
    _to_back_nav(w)
    for _ in range(after - 1):
        _block_until_resent(w, SWEPT)
        assert w.job.leg.kind == BACK_NAV
    _block_until_resent(w, SWEPT)
    assert w.job.leg.kind == BACK and len(_skips(w)) == 1


@pytest.mark.parametrize("how", ["failed", "rejected"])
def test_a_failed_or_rejected_goal_between_swept_blocks_starts_the_count_again(how):
    w = _world(3)
    _to_back_nav(w)
    for _ in range(2):
        _block_until_resent(w, SWEPT)
    goal, n = w.job.goal_id, len(w.moves())
    if how == "failed":
        w.finish(goal, success=False, reason="aborted")
    else:
        w.t.on_goal_rejected(CLEANER_NAME, goal)
        w.out += w.t.take_output()
    for _ in range(round((w.params.move_retry_wait_s + 2.0) / 0.1)):
        w.step()
        if len(w.moves()) > n:
            break
    assert len(w.moves()) > n and w.job.leg.kind == BACK_NAV
    _block_until_resent(w, SWEPT)
    assert w.job.leg.kind == BACK_NAV and not _skips(w)  # 실패가 끼었으니 1번째부터 다시
    for _ in range(2):
        _block_until_resent(w, SWEPT)
    assert w.job.leg.kind == BACK and len(_skips(w)) == 1
