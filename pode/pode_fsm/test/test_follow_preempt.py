"""(나) 로봇 쪽 확인: FollowPath가 도는 중에 새 이동 명령이 오면 CancelNav 없이 새 SendPath로 덮어쓰는지 본다."""
from pode_fsm.core import CancelNav, Finish, SendPath
from test_order import HERE, S1, S2, kinds, line, order, ready


def _move(fsm, gid, t, target, path):
    return fsm.move(gid, t, gid, target, path, HERE)


def test_a_new_move_to_replaces_a_running_follow_path_without_a_cancel():
    """(a) 청소 로봇식 MoveTo(주문 없음)가 FollowPath Move를 대신한다."""
    fsm = ready()
    first = _move(fsm, "m1", 0.0, (1.0, 0.3, 0.0), [(0.3, 0.3), (1.0, 0.3)])
    assert kinds(first) == ["SendPath"]
    cmds = _move(fsm, "m2", 0.1, (0.3, 1.0, 1.57), [(0.3, 0.3), (0.3, 1.0)])
    assert kinds(cmds) == ["Finish", "SendPath"]
    assert not [c for c in cmds if isinstance(c, CancelNav)]
    assert [c.goal_id for c in cmds if isinstance(c, Finish)] == ["m1"]
    assert [c.seq for c in cmds if isinstance(c, SendPath)] == [first[0].seq + 1]


def test_a_new_order_replaces_a_running_follow_path_order_without_a_cancel():
    """(b) 새 주문(update_id 0)이 FollowPath 구간을 달리는 주문을 대신한다."""
    fsm = ready()
    first = order(fsm, "o1", 0.0, [S1, S2])
    assert kinds(first) == ["SendPath"]
    cmds = order(fsm, "o2", 0.1, [line(1, 0.3, 0.9, y=0.3)], oid="o2")
    assert "CancelNav" not in kinds(cmds)
    assert kinds(cmds) == ["Finish", "SendPath"]
    assert [c.goal_id for c in cmds if isinstance(c, Finish)] == ["o1"]
