"""pode1 트레이 기둥 거르개: start.sh의 TRAY_FILTER=1 + TRAY_WINDOWS + TRAY_MAX_RANGE_M, 기본 꺼짐."""
import importlib.util
import tempfile
from pathlib import Path

import pytest
from test_real_pode import KIT, _constant, _need_launch, _start_args


def test_start_tray_filter_is_off_by_default():
    run, args = _start_args(Path(tempfile.mkdtemp()), {})
    assert run.returncode == 0, run.stdout + run.stderr
    assert not [a for a in args if a.startswith("tray_")]


def test_start_tray_filter_passes_windows_and_range(tmp_path):
    run, args = _start_args(tmp_path, {"TRAY_FILTER": "1", "TRAY_WINDOWS": "-39,-26;31,40",
                                       "TRAY_MAX_RANGE_M": "0.25"})
    assert run.returncode == 0, run.stdout + run.stderr
    assert "tray_windows:=-39,-26;31,40" in args and "tray_max_range_m:=0.25" in args


@pytest.mark.parametrize("extra, text", [
    ({"TRAY_FILTER": "yes"}, "bad TRAY_FILTER"),
    ({"TRAY_FILTER": "1"}, "bad TRAY_WINDOWS"),
    ({"TRAY_FILTER": "1", "TRAY_WINDOWS": "1,2;x"}, "bad TRAY_WINDOWS"),
    ({"TRAY_FILTER": "1", "TRAY_WINDOWS": "-39,-26"}, "bad TRAY_MAX_RANGE_M"),
    ({"TRAY_FILTER": "1", "TRAY_WINDOWS": "-39,-26", "TRAY_MAX_RANGE_M": "0"},
     "bad TRAY_MAX_RANGE_M"),
    ({"TRAY_FILTER": "1", "TRAY_WINDOWS": "-39,-26", "TRAY_MAX_RANGE_M": "-1"},
     "bad TRAY_MAX_RANGE_M"),
    ({"TRAY_WINDOWS": "-39,-26"}, "need TRAY_FILTER=1"),
    ({"TRAY_FILTER": "0", "TRAY_MAX_RANGE_M": "0.25"}, "need TRAY_FILTER=1"),
])
def test_start_refuses_bad_tray_filter(tmp_path, extra, text):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 2 and text in run.stdout and args is None
    assert "params ok" not in run.stdout


def test_launch_declares_tray_args_default_off_and_passes_them_to_nav2():
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch_tray",
                                                  KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    decl = {a.name: "".join(t.text for t in a.default_value)
            for a in mod.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument) and a.name.startswith("tray_")}
    assert decl == {"tray_windows": "", "tray_max_range_m": "0.0"}
    assert {"tray_windows", "tray_max_range_m"} <= set(_constant("NAV2_ARGS"))
