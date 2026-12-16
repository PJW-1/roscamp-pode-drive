"""Phony 노드와 세우기 노드를 함께 켠다: 같은 팔을 두고 서로 겹치지 않는지."""
import json
import sys
from importlib.util import find_spec

import pytest
from phony_bench import DOMAIN as PHONY_DOMAIN
from phony_bench import Bench as PhonyBench
from stand_bench import (
    StandBench,
    hold,
    no_relay_left,
    runs,
    set_mode,
    setup_environment,
    wait_until,
)

pytestmark = pytest.mark.skipif(find_spec("phony") is None, reason="the phony package is not here")


@pytest.fixture
def both(tmp_path, monkeypatch):
    setup_environment(tmp_path, monkeypatch, 1.0)
    phony = PhonyBench(tmp_path)
    phony.estop(False)
    phony.mode()
    stand = StandBench(tmp_path, phony_state=False, domain=PHONY_DOMAIN)
    wait_until(lambda: stand.node.arm is not None, what="the state from the real Phony node")
    yield phony, stand
    stand.close()
    phony.close()


@pytest.fixture
def both_home(tmp_path, monkeypatch):
    """두 노드 모두 return_home을 켠 경우."""
    setup_environment(tmp_path, monkeypatch, 0.1)
    phony = PhonyBench(tmp_path, return_home=True)
    phony.estop(False)
    phony.mode()
    stand = StandBench(tmp_path, phony_state=False, domain=PHONY_DOMAIN, return_home=True)
    wait_until(lambda: stand.node.arm is not None, what="the state from the real Phony node")
    yield phony, stand
    stand.close()
    phony.close()


def test_swap_and_stand_take_turns_without_a_person(both_home, tmp_path):
    phony, stand = both_home
    set_mode(tmp_path, '"home"')
    for _ in range(2):
        assert phony.swap().result()[0] == "SUCCEEDED"
        assert phony.state().state == "IDLE"
        wait_until(lambda: stand.node.arm.state == "IDLE", what="IDLE seen")
        assert stand.stand().answer() == ("SUCCEEDED", True, "")
        assert not hold(tmp_path).exists()


def test_a_failed_stand_blocks_both_until_a_person_checks_home(both_home, tmp_path):
    from phony import arm_home
    phony, stand = both_home
    goal = stand.standing()
    goal.cancel()
    assert goal.answer()[2] == "CANCELED"
    with open(tmp_path / "arm.jsonl", "a") as f:        # 시험의 팔을 HOME이 아닌 곳에 둔다
        f.write(json.dumps({"t": 0, "cmd": "stop", "value": [40, 0, 0, 0, 0, 0]}) + "\n")
    for _ in range(2):
        assert phony.swap().result()[1].reason == "NOT_READY"
        assert stand.stand().answer()[2] == "NOT_READY"
    values = {"robot_port": str(tmp_path / "arm_port"), "robot_baud": 1000000, "put_empty_python": sys.executable,
              "arm_lock_file": str(tmp_path / "arm.lock"), "home_tolerance_deg": 5.0}
    assert not arm_home.run(values, False, "nobody@fake-pi", 10, lambda: False).home
    assert arm_home.run(values, True, "nobody@fake-pi", 10, lambda: False).home
    set_mode(tmp_path, '"home"')
    assert stand.stand().answer()[0] == "SUCCEEDED"
    assert phony.swap().result()[0] == "SUCCEEDED"


def test_no_swap_while_standing_nor_until_a_person_clears_the_arm(both, tmp_path):
    phony, stand = both
    goal = stand.standing()
    assert phony.swap().result()[1].reason == "NOT_READY"
    goal.cancel()
    assert goal.answer()[2] == "CANCELED"
    no_relay_left(tmp_path)
    moves = len(phony.arm("move"))
    assert phony.swap().result()[1].reason == "NOT_READY", "the arm is still at the box"
    assert len(phony.arm("move")) == moves
    hold(tmp_path).unlink()                             # 사람이 팔을 홈으로 옮기고 지움
    assert phony.swap(put_empty=False).result()[0] == "SUCCEEDED"


def test_no_stand_while_swapping(both, tmp_path):
    phony, stand = both
    swap = phony.swap(put_empty=False)
    phony.wait_moves(1)
    assert stand.stand().answer() == ("ABORTED", False, "NOT_READY")
    assert runs(tmp_path) == 0
    assert swap.result()[0] == "SUCCEEDED" and phony.arm("stop") == []


def test_the_pi_lock_decides_when_the_state_is_late(both, tmp_path):
    """교환이 막 시작돼 상태가 아직 IDLE로 보여도, Pi의 잠금이 둘째 프로그램을 막는다."""
    phony, stand = both
    stand.node.refusal = lambda: None
    swap = phony.swap(put_empty=False)
    phony.wait_moves(1)
    assert stand.stand().answer() == ("ABORTED", False, "NOT_READY")
    assert runs(tmp_path) == 0
    assert swap.result()[0] == "SUCCEEDED" and phony.arm("stop") == []


def test_a_stand_that_never_moved_leaves_the_swap_free(both, tmp_path):
    phony, stand = both
    set_mode(tmp_path, '{"success": false, "reason": "RECOGNITION_ERROR", "moved": false}')
    assert stand.stand().answer()[2] == "RECOGNITION_ERROR"
    assert phony.swap(put_empty=False).result()[0] == "SUCCEEDED"


def test_releasing_the_phony_lock_stops_a_stand(both):
    phony, stand = both
    goal = stand.standing()
    assert phony.lock(False) == (True, "")
    assert goal.answer() == ("ABORTED", False, "LOCK_RELEASED")
    assert stand.stand().answer()[2] == "LOCK_RELEASED"


def test_the_emergency_stop_is_not_read_by_this_node(both):
    """2026-12-16 결정: 세우기 노드는 /safety/estop을 받지 않는다. 다만 Phony가 IDLE이 아니므로 새로 시작하지는 않는다."""
    phony, stand = both
    goal = stand.standing()
    phony.estop(True)
    wait_until(lambda: stand.node.arm.state == "ESTOP", what="ESTOP seen")
    assert stand.arm("stop") == [], "a running stand goes on"
    assert stand.stand().answer()[2] == "NOT_READY"
    goal.cancel()
    assert goal.answer()[2] == "CANCELED"
