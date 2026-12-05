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
                                       "TRAY_MAX_RANGE_M": "0.12"})
    assert run.returncode == 0, run.stdout + run.stderr
    assert "tray_windows:=-39,-26;31,40" in args and "tray_max_range_m:=0.12" in args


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
    ({"TRAY_FILTER": "0", "TRAY_MAX_RANGE_M": "0.12"}, "need TRAY_FILTER=1"),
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


def _start_ns(tmp_path, ns, extra):
    import subprocess
    import time

    import test_real_pode as t
    import shutil
    kit = tmp_path / "kit"
    kit.mkdir()
    for name in ("start.sh", "env.sh", "net.sh"):
        shutil.copy(KIT / name, kit)
    (kit / "make_params.py").write_text("print('params ok')\n")
    fake = tmp_path / "bin"
    fake.mkdir()
    seen = tmp_path / "ros2.args"
    (fake / "ros2").write_text(f'#!/bin/bash\nprintf "%s\n" "$@" > "{seen}"\n')
    (fake / "ros2").chmod(0o755)
    env = {"PATH": f"{fake}:/usr/bin:/bin", **t._robot_home(tmp_path), **extra}
    run = subprocess.run(["bash", str(kit / "start.sh"), ns, "0.12", "0.10", "1.5708"],
                         env=env, capture_output=True, text=True, timeout=30)
    time.sleep(0.5)
    return run, seen.exists() and bool(seen.read_text().strip())


@pytest.mark.parametrize("ns", ["pode2", "pode3"])
def test_start_refuses_the_tray_filter_on_other_robots(tmp_path, ns):
    run, launched = _start_ns(tmp_path, ns, {"TRAY_FILTER": "1", "TRAY_WINDOWS": "-39,-26",
                                             "TRAY_MAX_RANGE_M": "0.12"})
    assert run.returncode == 2 and "pode1" in run.stdout and not launched


def test_start_allows_the_tray_filter_on_pode1(tmp_path):
    run, launched = _start_ns(tmp_path, "pode1", {"TRAY_FILTER": "1", "TRAY_WINDOWS": "-39,-26",
                                                  "TRAY_MAX_RANGE_M": "0.12"})
    assert run.returncode == 0 and launched


@pytest.mark.parametrize("windows", ["1..2,3", "181,20", "-181,0", "1,2,3", "1e1,2", "+5,6", "5,"])
def test_start_validates_windows_like_parse_windows(tmp_path, windows):
    run, args = _start_args(tmp_path, {"TRAY_FILTER": "1", "TRAY_WINDOWS": windows,
                                       "TRAY_MAX_RANGE_M": "0.12"})
    assert run.returncode == 2 and "bad TRAY_WINDOWS" in run.stdout and args is None


@pytest.mark.parametrize("windows", ["170,-170", "-180,180", ".5,10.", "-39,-26;31,40;"])
def test_start_accepts_windows_parse_windows_accepts(tmp_path, windows):
    import sys
    sys.path.insert(0, str(KIT.parents[1] / "pode" / "pode_scan_filter"))
    from pode_scan_filter.tray_mask import parse_windows
    parse_windows(windows)
    run, args = _start_args(tmp_path, {"TRAY_FILTER": "1", "TRAY_WINDOWS": windows,
                                       "TRAY_MAX_RANGE_M": "0.12"})
    assert run.returncode == 0, run.stdout


@pytest.mark.parametrize("value", ["0.16", "0.2", "1", "0.151"])
def test_start_refuses_a_tray_range_above_15_cm(tmp_path, value):
    run, args = _start_args(tmp_path, {"TRAY_FILTER": "1", "TRAY_WINDOWS": "-39,-26",
                                       "TRAY_MAX_RANGE_M": value})
    assert run.returncode == 2 and "bad TRAY_MAX_RANGE_M" in run.stdout and args is None


def test_start_allows_a_tray_range_of_exactly_15_cm(tmp_path):
    run, args = _start_args(tmp_path, {"TRAY_FILTER": "1", "TRAY_WINDOWS": "-39,-26",
                                       "TRAY_MAX_RANGE_M": "0.15"})
    assert run.returncode == 0 and "tray_max_range_m:=0.15" in args


@pytest.mark.parametrize("windows", ["1,2\n;0,181", "1,2\n", "1, 2", " 1,2", "1,2 ", "1\t,2",
                                     "-39,-26; 31,40", "1,2;\t3,4"])
def test_start_refuses_any_whitespace_in_windows(tmp_path, windows):
    run, args = _start_args(tmp_path, {"TRAY_FILTER": "1", "TRAY_WINDOWS": windows,
                                       "TRAY_MAX_RANGE_M": "0.12"})
    assert run.returncode == 2 and "bad TRAY_WINDOWS" in run.stdout and args is None


def _guard(mod, ns, windows):
    import launch
    from launch.actions import OpaqueFunction
    ctx = launch.LaunchContext()
    ctx.launch_configurations.update({"namespace": ns, "tray_windows": windows})
    [guard] = [a for a in mod.generate_launch_description().entities
               if isinstance(a, OpaqueFunction) and a._OpaqueFunction__function.__name__ ==
               "_tray_guard"]
    return guard.execute(ctx)


def _launch_module():
    _need_launch()
    spec = importlib.util.spec_from_file_location("real_pode_launch_guard",
                                                  KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    return mod


@pytest.mark.parametrize("ns", ["pode2", "pode3", "pode10", ""])
def test_launch_refuses_tray_windows_off_pode1(ns):
    with pytest.raises(ValueError, match="pode1"):
        _guard(_launch_module(), ns, "-39,-26")


@pytest.mark.parametrize("ns, windows", [("pode1", "-39,-26"), ("pode2", ""), ("pode3", "")])
def test_launch_allows_pode1_with_windows_and_any_robot_without(ns, windows):
    assert _guard(_launch_module(), ns, windows) in (None, [])
