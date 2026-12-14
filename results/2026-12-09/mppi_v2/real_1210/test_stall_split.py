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


def test_leg_pieces_clip_to_window():
    cmd = [(0.90, 0.0, 0.5), (0.95, 0.0, 0.5), (1.00, 0.0, 0.5), (1.05, 0.0, 0.5), (2.05, 0.0, 0.5)]
    # 창 [1.0, 2.0]: 창 앞에서 시작한 조각은 창 안 부분만, 창 뒤 명령은 빠진다
    assert ss.leg_pieces(cmd, lambda k: True, 1.0, 2.0) == [(2, 3)]


def test_busy_at_uses_piece_span():
    spans = [(1.0, 1.0), (2.0, 2.2)]
    assert ss.busy_at(1.0, spans) and ss.busy_at(2.1, spans)
    assert not ss.busy_at(1.05, spans)  # 한 명령짜리 조각이 끝난 뒤는 회전 중이 아니다
    assert not ss.busy_at(2.25, spans)


def test_trig_after_counts_start_at_same_time():
    assert ss.trig_after(2.0, [2.0])
    assert ss.trig_after(2.0, [2.3]) and not ss.trig_after(2.0, [2.31])
    assert not ss.trig_after(2.0, [1.9])


def test_handoff_pieces_match_find_handoffs_and_pair_by_index():
    import cell_summary_f285bdd0 as cs
    # 회전 조각 뒤 같은 시각의 전진 명령, 시작 · 끝 시각이 같은 두 조각, 다음 조각이 먼저 오는 경우
    cmd = [(0.0, 0.0, 0.5), (0.05, 0.0, 0.5), (0.05, 0.1, 0.0),
           (1.0, 0.0, 0.4), (1.0, 0.0, 0.0), (1.0, 0.0, 0.4), (1.1, 0.1, 0.0),
           (2.0, 0.0, 0.3), (2.05, 0.0, 0.0), (2.1, 0.0, 0.3), (2.2, 0.1, 0.0)]
    hp = ss.handoff_pieces(cmd)
    assert [t for t, _ in hp] == cs.find_handoffs(cmd)
    assert hp[0] == (0.05, (0, 1))
    assert hp[1] == (1.1, (5, 5))  # 시각이 같은 앞 조각 (3, 3)이 아니라 바로 앞 조각
    assert hp[-1] == (2.2, (9, 9))


def test_parse_exclude():
    assert ss.parse_exclude(["t1:9,10, 12", "t2:3"]) == {"t1": {"9", "10", "12"}, "t2": {"3"}}
    assert ss.parse_exclude([]) == {}


def test_parse_exclude_rejects_bad_forms_and_normalizes_idx():
    import pytest
    assert ss.parse_exclude(["t:09"]) == {"t": {"9"}}
    for bad in (["t9"], ["t:9 10"], [":9"], ["t:"], ["t:-1"]):
        with pytest.raises(ValueError):
            ss.parse_exclude(bad)


def test_check_skip_requires_known_idx():
    import pytest
    ss.check_skip("t", {"9"}, ["8", "9"])
    with pytest.raises(ValueError):
        ss.check_skip("t", {"99"}, ["8", "9"])


def test_overshoot_bound_body_turn_and_bound():
    import math
    import overshoot_bound as ob
    assert abs(ob.body_turn([0.1, 0.3, 0.2, -0.2]) - 0.3) < 1e-9
    assert abs(ob.body_turn([3.1, -3.1]) - (2 * math.pi - 6.2)) < 1e-9
    assert ob.bounded(3.0, 0.5) == 0.5 and ob.bounded(0.2, 0.5) == 0.2
    assert ob.scene_of("FollowPathGoal") == "RPP" and ob.scene_of("FollowPathMPPI_G_settle_A3_e_f_g") == "A3g"
    assert ob.back_turn([0.0, 0.1, 0.2, 0.3]) < 1e-9
    assert abs(ob.back_turn([0.0, 0.2, 0.1, 0.3]) - 0.1) < 1e-9
    assert abs(ob.back_turn([3.1, -3.1, 3.1]) - (2 * math.pi - 6.2)) < 1e-9
    # 한 방향 270°: 감은 차이로 재면 180° 안으로 줄어든다
    ys = [math.atan2(math.sin(k * 0.3), math.cos(k * 0.3)) for k in range(16)]
    assert abs(ob.body_turn(ys) - 4.5) < 1e-9
