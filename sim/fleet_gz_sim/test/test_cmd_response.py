"""cmd_response: 지연 + 1차 응답 로직, 인자 형식, 브리지와 노드 배선."""
import math

import pytest

from fleet_gz_sim.cmd_response import CmdResponse, parse_spec


def run_logic(spec, inputs, times):
    """inputs: [(t, v, w)]를 넣으며 times마다 step한 (v, w) 목록."""
    logic = CmdResponse(parse_spec(spec))
    out, pending = [], sorted(inputs)
    for t in times:
        while pending and pending[0][0] <= t:
            logic.push(*pending.pop(0))
        out.append(logic.step(t))
    return out


def test_zero_delay_and_tau_pass_the_input_through():
    times = [i * 0.01 for i in range(20)]
    inputs = [(0.0, 0.1, 0.5), (0.05, -0.2, 0.0), (0.12, 0.0, -1.0)]
    out = run_logic("", inputs, times)
    for t, (v, w) in zip(times, out):
        want = [x for x in inputs if x[0] <= t][-1]
        assert (v, w) == (want[1], want[2])


def test_pure_delay_holds_zero_then_steps():
    times = [i * 0.01 for i in range(10)]
    out = run_logic("v_delay=0.03,w_delay=0.05", [(0.0, 0.1, 0.4)], times)
    assert [v for v, _ in out] == [0.0] * 3 + [0.1] * 7
    assert [w for _, w in out] == [0.0] * 5 + [0.4] * 5


def test_first_order_response_follows_the_time_constant():
    tau = 0.05
    times = [i * 0.01 for i in range(31)]
    out = run_logic(f"v_tau={tau}", [(0.0, 0.2, 0.0)], times)
    # 입력은 t=0, 첫 step도 t=0이라 dt=0: 응답은 다음 step부터 오른다
    assert out[0][0] == 0.0
    assert out[5][0] == pytest.approx(0.2 * (1 - math.exp(-0.05 / tau)))
    assert out[30][0] == pytest.approx(0.2 * (1 - math.exp(-0.3 / tau)))
    assert all(a[0] <= b[0] for a, b in zip(out, out[1:]))


def test_delay_and_tau_compose():
    times = [i * 0.01 for i in range(20)]
    out = run_logic("v_delay=0.05,v_tau=0.05", [(0.0, 0.1, 0.0)], times)
    assert all(v == 0.0 for v, _ in out[:5])
    assert out[5][0] == pytest.approx(0.1 * (1 - math.exp(-0.01 / 0.05)))


def test_deadband_zeroes_small_linear_speed_only():
    out = run_logic("v_deadband=0.03", [(0.0, 0.02, 0.02), (0.01, 0.04, 0.02)], [0.0, 0.01])
    assert out == [(0.0, 0.02), (0.04, 0.02)]
    assert run_logic("v_deadband=0.03", [(0.0, -0.02, 0.0)], [0.0]) == [(0.0, 0.0)]


@pytest.mark.parametrize("bad", ["v_delay", "v_delay=x", "v_delay=-0.1", "v_tau=nan",
                                 "v_tau=inf", "speed=1", "v_delay=0.1;v_tau=1"])
def test_bad_spec_is_rejected(bad):
    with pytest.raises(ValueError, match="cmd_response"):
        parse_spec(bad)


def test_spec_parsing_fills_missing_keys_with_zero():
    spec = parse_spec(" v_delay=0.03, w_tau=0.06 ,")
    assert spec == {"v_delay": 0.03, "v_tau": 0.0, "w_delay": 0.0, "w_tau": 0.06,
                    "v_deadband": 0.0}
    assert set(parse_spec("").values()) == {0.0}


# ---- launch 배선 ----
launch_parts = pytest.importorskip("fleet_gz_sim.launch_parts")


def test_bridge_is_unchanged_when_off():
    args, remaps = launch_parts.bridge_args("pode1")
    assert args == launch_parts.bridge_args("pode1", False)[0]
    assert "/model/pode1/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist" in args
    assert ("/model/pode1/cmd_vel", "/pode1/cmd_vel") in remaps
    assert not any("cmd_vel_gz" in b for _, b in remaps)


def test_bridge_remaps_only_cmd_vel_when_on():
    off = launch_parts.bridge_args("pode1")
    on = launch_parts.bridge_args("pode1", True)
    assert on[0] == off[0]  # gz 쪽 인자는 같다
    changed = [(a, b) for a, b in on[1] if (a, b) not in off[1]]
    assert changed == [("/model/pode1/cmd_vel", "/pode1/cmd_vel_gz")]
    assert len(on[1]) == len(off[1])


class Made:
    def __init__(self, **kwargs):
        self.kw = kwargs


@pytest.fixture
def made(monkeypatch):
    monkeypatch.setattr(launch_parts, "Node", Made)


def test_bridge_node_follows_the_flag(made):
    assert launch_parts.bridge(["pode1"]).kw["remappings"] == launch_parts.bridge_args("pode1")[1]
    on = launch_parts.bridge(["pode1"], cmd_response=True).kw["remappings"]
    assert ("/model/pode1/cmd_vel", "/pode1/cmd_vel_gz") in on


def test_node_is_added_only_with_a_spec(made):
    assert launch_parts.cmd_response_nodes("pode1", "") == []
    assert launch_parts.cmd_response_nodes("pode1", "  ") == []
    [node] = launch_parts.cmd_response_nodes("pode1", "v_delay=0.03,w_tau=0.06")
    assert node.kw["executable"] == "cmd_response" and node.kw["package"] == "fleet_gz_sim"
    [params] = node.kw["parameters"]
    assert params == {"use_sim_time": True, "robot": "pode1", "spec": "v_delay=0.03,w_tau=0.06"}


def test_wrong_spec_stops_before_launch():
    with pytest.raises(ValueError, match="cmd_response"):
        launch_parts.cmd_response_nodes("pode1", "v_delay=oops")
