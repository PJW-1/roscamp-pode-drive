"""재시작 뒤 바구니 확인 대기 표시(C-01 F-18): 새 호출만 받지 않고 길 · 목표 · 점유는 그대로, 고장이 있으면 고장 사유가 먼저 보인다."""
from test_manager import call, drive, make
from test_mode_block import moves_to, ticks


def test_a_pode_waiting_for_a_basket_check_is_not_called():
    core, _ = make({"r1": "P-1"})
    core.traffic.set_basket_check("r1", True)
    call(core, 1000)
    out = ticks(core)
    assert not moves_to(out, "r1") and core.robot_view("r1")["phase"] != "FILLING"


def test_another_pode_takes_the_call_meanwhile():
    core, _ = make({"r1": "P-1", "r2": "P-2"})
    core.traffic.set_basket_check("r1", True)
    call(core, 1000)
    drive(core, ("r1", "r2"), lambda: core.robot_view("r2")["phase"] == "FILLING")


def test_it_keeps_its_zones_and_goal():
    core, _ = make({"r1": "P-1"})
    call(core, 1000)
    out = []
    for _ in range(40):
        out += core.tick()
        if core.traffic.robot_view("r1")["goal_id"] is not None:
            break
    before = core.traffic.robot_view("r1")
    assert before["goal_id"] is not None
    core.traffic.set_basket_check("r1", True)
    ticks(core, 3)
    after = core.traffic.robot_view("r1")
    assert after["goal_id"] == before["goal_id"]
    assert after["held"] == before["held"]


def test_the_status_shows_basket_check_without_a_fault():
    core, _ = make({"r1": "P-1"})
    core.traffic.set_basket_check("r1", True)
    v = core.traffic.status_view("r1")
    assert (v["fault"], v["fault_reason"]) == ("NONE", "BASKET_CHECK")


def test_a_fault_hides_the_basket_check_reason():
    core, _ = make({"r1": "P-1"})
    core.traffic.set_basket_check("r1", True)
    core.traffic.on_robot_fault("r1", "ROBOT_ERROR")
    assert core.traffic.status_view("r1")["fault_reason"] == "ROBOT_ERROR"


def test_basket_check_refusal_reasons():
    core, _ = make({"r1": "P-1"})
    assert "not waiting" in core.traffic.basket_check_refusal("r1")
    core.traffic.set_basket_check("r1", True)
    assert core.traffic.basket_check_refusal("r1") == ""
    core.traffic.set_basket_check("r1", False)
    assert "not waiting" in core.traffic.basket_check_refusal("r1")
    core.traffic.set_basket_check("nobody", True)  # 모르는 로봇: 예외 없이 무시
    assert "not waiting" in core.traffic.basket_check_refusal("nobody")


def test_basket_check_refusal_while_moving():
    core, _ = make({"r1": "P-1"})
    call(core, 1000)
    for _ in range(40):
        core.tick()
        if core.traffic.robot_view("r1")["goal_id"] is not None:
            break
    core.traffic.set_basket_check("r1", True)
    assert core.traffic.basket_check_refusal("r1").endswith("is moving")


def test_basket_check_refusal_while_faulted():
    core, _ = make({"r1": "P-1"})
    core.traffic.set_basket_check("r1", True)
    core.traffic.on_robot_fault("r1", "ROBOT_ERROR")
    assert "clear it first" in core.traffic.basket_check_refusal("r1")


def test_basket_check_refusal_while_out_of_contact():
    """통신이 끊기면 멈춰 있는지 알 수 없어 풀지 않는다."""
    core, now = make({"r1": "P-1"})
    core.traffic.set_basket_check("r1", True)
    now[0] += core.params.comm_timeout_s + 1.0
    core.tick()
    assert "COMM_LOST" in core.traffic.basket_check_refusal("r1")
