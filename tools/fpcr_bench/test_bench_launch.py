"""bench.launch.py: 스캔 없는 운동학 판이라 pode_fsm 시작 자리 확인을 끄고 띄운다."""
import importlib.util
from pathlib import Path

import pytest

pytest.importorskip("launch_ros")
from launch import LaunchContext  # noqa: E402

HERE = Path(__file__).resolve().parent


def _fsm_params(fsm_params=""):
    spec = importlib.util.spec_from_file_location("bench_launch", HERE / "bench.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    seen = []
    mod.Node = lambda **kw: seen.append(kw) or kw  # 노드 인자만 받아 둔다
    ctx = LaunchContext()
    ctx.launch_configurations.update({"namespace": "pode3", "params": "p.yaml", "map": "m.yaml",
                                      "fsm_params": fsm_params, "log_level": "info"})
    mod._nodes(ctx)
    return [kw for kw in seen if kw.get("package") == "pode_fsm"][0]["parameters"]


def test_the_bench_turns_the_start_check_off():
    assert _fsm_params()[0]["loc_trust"] is False


def test_a_params_file_still_comes_last_so_it_can_turn_it_back_on():
    params = _fsm_params("over.yaml")
    assert params[0]["loc_trust"] is False and params[-1] == "over.yaml"
