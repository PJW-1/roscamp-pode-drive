"""follow_wall_bag_check: 합성 scan으로 플러그인 벽 맞추기를 옮긴 것을 시험한다."""
import math
import random
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import follow_wall_bag_check as fw  # noqa: E402

# 실물 장착: lidar는 몸 기준 (-0.017, 0), 180° 돌아 있음
LIDAR = (-0.017, 0.0, math.pi)
N = 720
INC = 2 * math.pi / N


def wall_scan(dist, tilt, side=-1, noise=0.0, seed=1, lidar=LIDAR):
    """몸 기준 직선 벽(side 쪽, 수직 거리 dist, 몸 x축에 tilt 기울기)을 lidar 빔으로 찍는다."""
    rng = random.Random(seed)
    tx, ty, tyaw = lidar
    # 벽: n·p = dist, n = 벽 쪽 법선
    nx, ny = -math.sin(tilt) * side, math.cos(tilt) * side
    ranges = []
    for i in range(N):
        a = -math.pi + i * INC + tyaw
        dx, dy = math.cos(a), math.sin(a)
        den = nx * dx + ny * dy
        r = float("inf")
        if den > 1e-9:
            t = (dist - (nx * tx + ny * ty)) / den
            if t > 0:
                r = t + rng.gauss(0.0, noise)
        ranges.append(r)
    return ranges


def pts(ranges, scale=None):
    return fw.scan_points(ranges, -math.pi, INC, 0.05, 40.0, *LIDAR, scale=scale)[0]


def test_mt19937_matches_cpp_first_output():
    mt = fw.Mt19937(42)
    assert mt.next() == 1608637542


def test_fit_recovers_known_wall_distance_and_angle():
    ranges = wall_scan(0.104, math.radians(3.0), side=-1, noise=0.002)
    win = fw.select_window(pts(ranges), -1, fw.WINDOW)
    fit = fw.fit_line(win, fw.FIT)
    assert fit.ok
    assert abs(fit.dist - 0.104) < 0.002
    # 방향은 몸 x축에서 잰 각(±180° 같은 선)
    ang = math.degrees(math.remainder(math.atan2(fit.dy, fit.dx), math.pi))
    assert abs(ang - 3.0) < 0.5
    assert fit.inliers >= 60


def test_inf_and_short_beams_are_dropped():
    ranges = wall_scan(0.104, 0.0)
    ranges[0] = float("nan")
    ranges[1] = 0.03  # 최소 거리 미만
    ranges[2] = 50.0  # 최대 거리 넘음
    p, counts = fw.scan_points(ranges, -math.pi, INC, 0.05, 40.0, *LIDAR)
    assert counts["below_min"] == 1
    assert counts["above_max"] == 1
    assert counts["inf"] == sum(1 for r in ranges if not math.isfinite(r))
    assert len(p) == N - counts["inf"] - 2
    assert all(math.isfinite(x) and math.isfinite(y) for x, y in p)


def test_too_few_points_turns_fit_off():
    ranges = wall_scan(0.104, 0.0)
    win = fw.select_window(pts(ranges), -1, fw.WINDOW)[:7]
    fit = fw.fit_line(win, fw.FIT)
    assert not fit.ok
    assert fit.inliers == 7


def test_noisy_wall_over_rms_limit_is_off():
    # RANSAC 1 cm 문턱 안 인라이어의 잔차는 거의 8 mm를 못 넘으므로 상한을 낮춰 본다
    ranges = wall_scan(0.104, 0.0, noise=0.02, seed=3)
    win = fw.select_window(pts(ranges), -1, fw.WINDOW)
    fit = fw.fit_line(win, fw.FIT)
    assert fit.rms < 0.008
    assert not fw.fit_line(win, fw.Fit(max_rms=0.004)).ok


def test_window_takes_the_right_side_with_lidar_turned():
    ranges = wall_scan(0.104, 0.0, side=-1)
    p = pts(ranges)
    assert len(fw.select_window(p, -1, fw.WINDOW)) > 60
    assert fw.select_window(p, 1, fw.WINDOW) == []


def test_ransac_picks_wall_over_corner_and_object():
    ranges = wall_scan(0.104, 0.0, side=-1, noise=0.001)
    p = pts(ranges)
    # 모서리(벽에 수직인 면)와 작은 물체 점을 창 안에 섞는다
    extra = [(0.05, -0.104 + 0.004 * k) for k in range(1, 12)]
    extra += [(-0.03 + 0.002 * k, -0.07) for k in range(10)]
    win = fw.select_window(p + extra, -1, fw.WINDOW)
    fit = fw.fit_line(win, fw.FIT)
    assert fit.ok
    assert abs(fit.dist - 0.104) < 0.002
    assert abs(fit.ny) > 0.99


def test_scale_correction_undoes_short_reading():
    # 읽음 = 0.958 × 실제 + 0.0046
    true = 0.30
    read = 0.958 * true + 0.0046
    p, _ = fw.scan_points([read], 0.0, INC, 0.05, 40.0, 0.0, 0.0, 0.0, scale=(0.958, 0.0046))
    assert abs(p[0][0] - true) < 1e-9


def test_stale_scans_are_flagged():
    stamps = np.array([0.0, 0.1, 0.2, 0.9, 1.0])
    rx = stamps + 0.02
    ticks, ages = fw.tick_ages(stamps, rx, 0.0, 1.0, 20.0)
    stale = ages > 0.3
    # 0.2 scan을 0.7초 넘어서까지 쓰는 주기만 오래됨
    assert stale.any()
    assert all(0.5 < t < 0.93 for t in ticks[stale])
    assert not stale[ticks < 0.5].any()


def test_raycast_hits_wall_cell_edge():
    grid = fw.Grid(np.zeros((20, 20), dtype=np.int8), 0.01, 0.0, 0.0)
    grid.data[15, :] = 100  # y 0.15~0.16 칸
    d = fw.raycast(grid, 0.105, 0.045, math.pi / 2, 1.0, 65)
    assert abs(d - 0.105) < 1e-9
    assert fw.raycast(grid, 0.105, 0.045, -math.pi / 2, 1.0, 65) < 0


def test_measure_side_gives_zero_error_when_pose_is_right():
    grid = fw.Grid(np.zeros((40, 40), dtype=np.int8), 0.01, 0.0, 0.0)
    grid.data[30, :] = 100  # 벽 y 0.30
    pose = (0.2, 0.196, math.pi)  # 서쪽으로, 벽은 오른쪽 0.104
    ranges = wall_scan(0.104, 0.0, side=-1)
    m = fw.measure_side(pts(ranges), grid, pose, -1, fw.WALL)
    assert m.valid
    assert abs(m.error) < 0.002


def test_measure_wall_picks_the_nearer_valid_side():
    grid = fw.Grid(np.zeros((40, 40), dtype=np.int8), 0.01, 0.0, 0.0)
    grid.data[30, :] = 100  # 북쪽 벽 y 0.30
    grid.data[9, :] = 100  # 남쪽 면 y 0.09~0.10
    pose = (0.2, 0.196, math.pi)
    p = pts(wall_scan(0.104, 0.0, side=-1)) + pts(wall_scan(0.096, 0.0, side=1))
    m = fw.measure_wall(p, grid, pose, fw.WALL)
    assert m.valid and m.side == 1


def test_runs_split_at_long_gaps():
    stamps = np.array([0.0, 0.1, 0.2, 10.0, 10.1, 10.5])
    runs = fw.split_runs(stamps, 5.0)
    assert runs == [(0, 2), (3, 5)]


def test_tick_age_uses_the_last_received_scan_like_the_plugin():
    # 늦게 받은 옛 scan이 새 scan을 덮어쓴다
    stamps = np.array([0.0, 0.1, 0.05])
    rx = np.array([0.01, 0.11, 0.12])
    ticks, ages = fw.tick_ages(stamps, rx, 0.0, 0.2, 20.0)
    k = np.argmin(np.abs(ticks - 0.15))
    assert abs(ages[k] - 0.10) < 1e-9


def test_diffs_skip_pairs_across_a_failed_scan():
    s = fw.pooled_diff_stats([[0.10, 0.10, None, 0.20, 0.20, 0.20]])
    # 0.10 → 0.20 차이는 실패 scan을 사이에 두므로 넣지 않는다
    assert s["diff_p95_abs"] < 1e-12


def test_segments_split_at_a_scan_outside_the_lane():
    times = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5]
    lane = (1.0, 0.882, math.pi)
    off = (1.0, 0.70, math.pi)
    poses = [lane] * 3 + [off] + [lane] * 2
    segs = fw.find_segments(times, poses, min_len=0.0)
    assert segs == [(0, 2), (4, 5)]


def test_raycast_uses_map_origin_yaw():
    # 90° 돌린 지도: 칸 x축이 map y축
    grid = fw.Grid(np.zeros((20, 20), dtype=np.int8), 0.01, 0.0, 0.0, math.pi / 2)
    grid.data[:, 15] = 100  # 칸 x 0.15 = map y 0.15
    d = fw.raycast(grid, -0.045, 0.105, math.pi / 2, 1.0, 65)
    assert abs(d - 0.045) < 1e-9


def test_bag_without_scan_topic_reads_as_empty(tmp_path):
    import pytest
    rosbag2_py = pytest.importorskip("rosbag2_py")
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String

    uri = str(tmp_path / "other_bag")
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    writer.create_topic(rosbag2_py.TopicMetadata(
        id=0, name="/other/chatter", type="std_msgs/msg/String", serialization_format="cdr"))
    writer.write("/other/chatter", serialize_message(String(data="x")), 1)
    del writer
    scans, odom, m2o, static = fw.read_bag(uri, "pode2")
    assert scans == [] and len(odom) == 0 and len(m2o) == 0 and static == {}


def test_bag_without_tf_reports_instead_of_crashing(tmp_path):
    import json
    import subprocess
    import pytest
    rosbag2_py = pytest.importorskip("rosbag2_py")
    from geometry_msgs.msg import TransformStamped
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage

    uri = str(tmp_path / "scan_only")
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    for i, (name, typ) in enumerate([("/pode2/scan", "sensor_msgs/msg/LaserScan"),
                                     ("/pode2/tf_static", "tf2_msgs/msg/TFMessage")]):
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=i, name=name, type=typ, serialization_format="cdr"))
    tf = TransformStamped()
    tf.header.frame_id = "base_footprint"
    tf.child_frame_id = "rplidar_link"
    tf.transform.rotation.w = 1.0
    writer.write("/pode2/tf_static", serialize_message(TFMessage(transforms=[tf])), 1)
    scan = LaserScan()
    scan.header.frame_id = "rplidar_link"
    scan.header.stamp.sec = 1
    scan.angle_increment = 0.01
    scan.range_min, scan.range_max = 0.05, 12.0
    scan.ranges = [0.1] * 10
    writer.write("/pode2/scan", serialize_message(scan), 2)
    del writer
    script = Path(__file__).resolve().parents[1] / "follow_wall_bag_check.py"
    out = subprocess.run([sys.executable, str(script), "--bag", uri, "--ns", "pode2",
                          "--scale", "1", "0", "--out", str(tmp_path / "o")],
                         capture_output=True, text=True)
    assert out.returncode == 0, out.stderr[-500:]
    res = json.loads(out.stdout.strip().splitlines()[-1])
    assert res == {"segments": [], "scans": 1, "note": "tf 없음"}
