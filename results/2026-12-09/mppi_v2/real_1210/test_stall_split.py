import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stall_split as ss  # noqa: E402


def test_label_cmds_follows_1202_rule():
    cmd = [(1.000, 0.1, 0.2), (1.100, 0.0, 0.5), (1.200, 0.0, 0.0), (1.300, 0.05, 0.0), (1.410, 0.0, 0.3)]
    ct = [0.990, 1.395]
    assert ss.label_cmds(cmd, ct) == ["mppi", "rot", "zero", "other", "mppi"]


def test_pieces_join_within_015s():
    cmd = [(0.0, -0.01, 0), (0.1, -0.02, 0), (0.4, -0.01, 0), (0.45, 0.1, 0)]
    assert ss.pieces(cmd, lambda k: cmd[k][1] < -ss.REV_V) == [(0, 1), (2, 2)]


def test_rot_class():
    arr = [1.0, 2.0, 3.0]
    assert ss.rot_class(1.1, 0.5, arr, 1.0) == ("새 경로(첫)", 1.0)
    assert ss.rot_class(2.2, 0.5, arr, 1.0) == ("새 경로(중간)", 2.0)
    assert ss.rot_class(2.5, 0.5, arr, 1.0) == ("그 밖", None)
    assert ss.rot_class(2.1, 0.05, arr, 1.0) == ("goal 방향", None)


def test_heading_ratio_bins():
    h = ss.heading_ratio([0.1, -0.3, 0.45, 0.6, -1.0])
    assert h["n"] == 5 and h[">0.25"] == 0.8 and h[">0.39"] == 0.6 and h[">0.5"] == 0.4 and h[">0.785"] == 0.2


def test_log_parsers(tmp_path):
    lg = tmp_path / "launch.log"
    lg.write_text("[component_container_isolated-7] [WARN] [1796899947.942895591] [pode2.controller_server]: "
                  "Control loop missed its desired rate of 20.0000 Hz. Current loop rate is 15.8 Hz.\n"
                  "[x] [WARN] [1796899948.0] [pode2.planner_server]: Control loop missed its desired rate\n")
    assert ss.missed_times(lg) == [1796899947.942895591]
    bl = tmp_path / "bag.log"
    bl.write_text("[INFO] [1796900886.952454276] [rosbag2_recorder]: Recording...\n")
    assert abs(ss.recording_t(bl) - 1796900886.952454276) < 1e-6


def test_near_angle_uses_point_ahead_of_robot():
    path = [(0.0, 0.0), (0.1, 0.0), (0.2, 0.0), (0.3, 0.0), (0.4, 0.0)]
    # 로봇이 0.14 m까지 와 있으면 판정 정의 표본점(0.2, 0)은 바로 앞 0.06 m, 참고 정의는 (0.3, 0) 근처
    pose = (0.19, 0.01, 0.0)
    assert ss.sample_point(path) == (0.2, 0.0)
    assert abs(ss.near_angle(path, pose)) < abs(__import__("cell_summary_f285bdd0").shim_angle(path, pose))
