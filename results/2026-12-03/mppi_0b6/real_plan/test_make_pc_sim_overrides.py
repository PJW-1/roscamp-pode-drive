"""make_pc_sim_overrides.py 시험."""
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import make_pc_sim_overrides as mo  # noqa: E402

SIM_G = yaml.safe_load((mo.REPO / "sim" / "fleet_gz_sim" / "nav_overrides" / "mppi_0b6.yaml")
                       .read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]


def test_overrides_hold_the_real_list_and_the_two_blocks_only(tmp_path):
    mo.main(["--out", str(tmp_path / "o.yaml")])
    ctl = yaml.safe_load((tmp_path / "o.yaml").read_text(encoding="utf-8"))["controller_server"][
        "ros__parameters"]
    assert set(ctl) == {"controller_plugins", "FollowPathMPPI", "FollowPathMPPI_G"}
    assert ctl["controller_plugins"] == ["FollowPath", "FollowPathThrough", "FollowPathReverse",
                                         "FollowPathGoal", "FollowPathMPPI", "FollowPathMPPI_G"]
    # G는 시뮬 G 칸과 같은 값. L1은 시뮬 L1 칸과 요약 줄 수준만 다르다(실물은 warn)
    assert ctl["FollowPathMPPI_G"] == SIM_G["FollowPathMPPI_G"]
    assert {**ctl["FollowPathMPPI"], "summary_level": "info"} == SIM_G["FollowPathMPPI_L1"]
    assert ctl["FollowPathMPPI"]["summary_level"] == "warn"
