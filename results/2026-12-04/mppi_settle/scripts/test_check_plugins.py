import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_plugins as cp  # noqa: E402

DATA = {"controller_server": {"ros__parameters": {
    "controller_plugins": ["A"],
    "A": {"plugin": "pode_timing_shim::TimingShim", "timed_controller": "pode_delay_comp::DelayCompShim",
          "inner_controller": "nav2_mppi_controller::MPPIController", "critics": ["CostCritic"]}}}}


def install(prefix: Path, base: str, pkg: str, lib: str, classes: list[str], make_so=True):
    idx = prefix / "share" / "ament_index" / "resource_index" / f"{base}__pluginlib__plugin"
    idx.mkdir(parents=True, exist_ok=True)
    (idx / pkg).write_text(f"share/{pkg}/{base}.xml", encoding="utf-8")
    (prefix / "share" / pkg).mkdir(parents=True, exist_ok=True)
    body = "".join(f'<class type="{c}" base_class_type="x"/>' for c in classes)
    (prefix / "share" / pkg / f"{base}.xml").write_text(f'<library path="{lib}">{body}</library>', encoding="utf-8")
    if make_so:
        (prefix / "lib").mkdir(exist_ok=True)
        (prefix / "lib" / f"lib{lib}.so").write_text("", encoding="utf-8")


def test_classes_come_from_shim_keys_and_critics():
    assert cp.classes_of(DATA) == {"pode_timing_shim::TimingShim": "nav2_core",
                                   "pode_delay_comp::DelayCompShim": "nav2_core",
                                   "nav2_mppi_controller::MPPIController": "nav2_core",
                                   "mppi::critics::CostCritic": "nav2_mppi_controller"}


def full(tmp_path):
    opt, mine = tmp_path / "opt", tmp_path / "mine"
    install(opt, "nav2_core", "nav2_mppi_controller", "mppi_controller", ["nav2_mppi_controller::MPPIController"])
    install(opt, "nav2_mppi_controller", "nav2_mppi_controller", "mppi_critics", ["mppi::critics::CostCritic"])
    install(mine, "nav2_core", "pode_timing_shim", "pode_timing_shim_plugin", ["pode_timing_shim::TimingShim"])
    install(mine, "nav2_core", "pode_delay_comp", "pode_delay_comp_plugin", ["pode_delay_comp::DelayCompShim"])
    return opt, mine


def test_all_registered(tmp_path):
    opt, mine = full(tmp_path)
    lines, ok = cp.check(DATA, [mine, opt], (mine, ["pode_timing_shim", "pode_delay_comp"]))
    assert ok, lines


def test_a_missing_package_is_caught(tmp_path):
    # 12-03 새벽 사고: pode_timing_shim이 빌드에서 빠졌다
    opt, mine = full(tmp_path)
    (mine / "share" / "ament_index" / "resource_index" / "nav2_core__pluginlib__plugin" / "pode_timing_shim").unlink()
    lines, ok = cp.check(DATA, [mine, opt])
    assert not ok and "MISSING pode_timing_shim::TimingShim (base nav2_core)" in lines


def test_a_missing_library_file_is_caught(tmp_path):
    opt, mine = full(tmp_path)
    (mine / "lib" / "libpode_delay_comp_plugin.so").unlink()
    assert not cp.check(DATA, [mine, opt])[1]


def test_a_class_from_another_install_is_caught(tmp_path):
    opt, mine = full(tmp_path)
    other = tmp_path / "other"
    install(other, "nav2_core", "pode_delay_comp", "pode_delay_comp_plugin", ["pode_delay_comp::DelayCompShim"])
    lines, ok = cp.check(DATA, [other, mine, opt], (mine, ["pode_delay_comp"]))
    assert not ok and any(x.startswith("WRONG_PREFIX pode_delay_comp::DelayCompShim") for x in lines)


def test_main_returns_one_when_missing(tmp_path, capsys):
    f = tmp_path / "o.yaml"
    f.write_text("controller_server:\n  ros__parameters:\n    A: {plugin: 'x::Y'}\n", encoding="utf-8")
    assert cp.main([str(f), "--prefixes", str(tmp_path)]) == 1
    assert "MISSING x::Y" in capsys.readouterr().out
