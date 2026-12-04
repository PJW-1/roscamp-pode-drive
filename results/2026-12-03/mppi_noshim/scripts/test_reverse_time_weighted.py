"""reverse_time_weighted.py의 멈춤 구간과 겹침 계산 시험(rosbag2 없이 돈다)."""
import importlib.util
import sys
import types
from pathlib import Path

for name in ("rosbag2_py", "geometry_msgs", "geometry_msgs.msg", "nav_msgs", "nav_msgs.msg",
             "rclpy", "rclpy.serialization"):
    sys.modules.setdefault(name, types.ModuleType(name))
sys.modules["geometry_msgs.msg"].Twist = sys.modules["geometry_msgs.msg"].TwistStamped = object
sys.modules["nav_msgs.msg"].Odometry = object
sys.modules["rclpy.serialization"].deserialize_message = None
_spec = importlib.util.spec_from_file_location("rtw", Path(__file__).with_name("reverse_time_weighted.py"))
rtw = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(rtw)


def test_stop_span_needs_10s_within_5cm():
    still = [[t * 0.5, 0.0, 0.01 * (t % 2), 0.0] for t in range(25)]  # 12 s, 1 cm 떨림
    moving = [[12.5 + t * 0.5, 0.1 * (t + 1), 0.0, 0.0] for t in range(4)]
    assert rtw.truth_stop_spans(still + moving) == [(0.0, 12.0)]


def test_rotation_in_place_counts_as_stop():
    spin = [[t * 0.5, 0.0, 0.0, 0.3 * t] for t in range(23)]  # 제자리에서 돌기만 11 s
    assert rtw.truth_stop_spans(spin) == [(0.0, 11.0)]


def test_short_stop_is_not_a_span():
    pts = [[t * 0.5, 0.0, 0.0, 0.0] for t in range(19)] + [[9.5, 0.2, 0.0, 0.0]]
    assert rtw.truth_stop_spans(pts) == []


def test_overlap_cuts_at_span_edges():
    assert abs(rtw.overlap(9.9, 10.1, [(10.0, 20.0)]) - 0.1) < 1e-9
    assert rtw.overlap(0.0, 0.2, [(10.0, 20.0)]) == 0.0


def test_overlapping_stops_are_merged():
    # 0~10 s 0 m, 11~19 s 0.049 m, 20~28 s 0.098 m: 11~28 s도 11 s 위치에서 0.05 m 안에 17 s 머문 멈춤이다
    pts = [[float(t), 0.0, 0.0, 0.0] for t in range(0, 11)]
    pts += [[float(t), 0.049, 0.0, 0.0] for t in range(11, 20)]
    pts += [[float(t), 0.098, 0.0, 0.0] for t in range(20, 29)]
    assert rtw.truth_stop_spans(pts) == [(0.0, 28.0)]
