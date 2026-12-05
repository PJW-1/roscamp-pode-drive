"""트레이 기둥 거르개: 기본 꺼짐, 창을 주면 거르개가 뜨고 costmap이 거른 scan을 읽는다(ROS 2 필요)."""
from pathlib import Path

import pytest

pytest.importorskip("launch_ros")
from test_nav2_launch import _expand, _obstacle_layers  # noqa: E402


def test_tray_filter_is_off_by_default():
    _, found = _expand("false")
    assert "/pode1/scan_filter" not in [n.node_name for n, _ in found]
    for layer in _obstacle_layers(found).values():
        assert layer["scan"]["topic"] == "/pode1/scan"


def test_tray_windows_start_the_filter_without_the_inf_clearing_overlay():
    _, found = _expand("false", tray_windows="-39,-26;31,40", tray_max_range_m="0.25")
    [scan_filter] = [n for n, _ in found if n.node_name == "/pode1/scan_filter"]
    given = "".join(Path(path).read_text(encoding="utf-8")
                    for path, is_file in scan_filter._Node__expanded_parameter_arguments if is_file)
    assert "-39,-26;31,40" in given and "tray_max_range_m: 0.25" in given
    for layer in _obstacle_layers(found).values():
        assert layer["scan"]["topic"] == "/pode1/scan_filtered"
        assert not layer["scan"].get("inf_is_valid", False)
