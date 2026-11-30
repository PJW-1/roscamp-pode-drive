"""mppi_timing/timing_report: 합성 로그와 (ROS가 있으면) 합성 bag으로 요약과 판정을 시험한다."""
import subprocess
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS / "mppi_timing"))

import timing_report as tr  # noqa: E402

HEAD = "[controller_server-6] [INFO] [1764570000.123456789] [controller_server]: "


def win(n, p50, p95, mx, over=0, name="FollowPathMPPI", window_s=10.0):
    return (f"{HEAD}timing {name}: n={n} p50={p50:.2f} p95={p95:.2f} max={mx:.2f} "
            f"over_slow={over} window_s={window_s:.1f} slow_ms=50.0")


def total(n, p50, p95, mx, over=0, name="FollowPathMPPI"):
    return (f"{HEAD}timing_total {name}: n={n} p50={p50:.2f} p95={p95:.2f} max={mx:.2f} "
            f"over_slow={over} span_s=120.0 slow_ms=50.0")


def write(tmp_path, lines, name="launch.log"):
    p = tmp_path / name
    p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return p


def test_nearest_rank_matches_plugin():
    assert tr.nearest_rank(0.95, 20) == 19
    assert tr.nearest_rank(0.50, 20) == 10
    assert tr.nearest_rank(0.50, 1) == 1
    assert tr.nearest_rank(0.95, 200) == 190
    assert tr.nearest_rank(0.5, 0) == 0


def test_samples_exact_percentiles():
    s = tr.summarize_samples("/FollowPathMPPI/compute_ms", list(range(20, 0, -1)), 15.0)
    assert (s.n, s.p50, s.p95, s.max, s.over_slow) == (20, 10, 19, 20, 5)
    assert s.exact
    assert tr.summarize_samples("x", [], 50.0) is None


def test_single_total_line_is_used_over_windows(tmp_path):
    log = write(tmp_path, [
        "noise line",
        win(200, 12.3, 20.1, 31.0),
        win(200, 13.0, 25.0, 40.0, over=0),
        total(400, 12.6, 22.0, 40.0),
    ])
    [s] = tr.summarize_log(tr.parse_log_lines(log.read_text().splitlines()))
    assert s.source == "total" and s.exact
    assert (s.n, s.p50, s.p95, s.max, s.over_slow, s.slow_ms) == (400, 12.6, 22.0, 40.0, 0, 50.0)


def test_later_total_supersedes_earlier_in_same_run():
    lines = [total(100, 10.0, 15.0, 20.0), total(300, 11.0, 18.0, 30.0, over=1)]
    [s] = tr.summarize_log(tr.parse_log_lines(lines))
    assert (s.n, s.p95, s.over_slow, s.parts) == (300, 18.0, 1, 1)


def test_total_reset_combines_segments_as_upper_bound():
    # n이 줄면 다시 configure된 것: 두 구간을 합친다
    lines = [total(300, 11.0, 18.0, 30.0, over=1), total(50, 14.0, 21.0, 60.0, over=2)]
    [s] = tr.summarize_log(tr.parse_log_lines(lines))
    assert not s.exact and s.parts == 2
    assert (s.n, s.p50, s.p95, s.max, s.over_slow) == (350, 14.0, 21.0, 60.0, 3)


def test_windows_only_gives_upper_bound():
    lines = [win(200, 12.0, 20.0, 31.0), win(150, 15.0, 28.0, 55.0, over=2),
             win(10, 11.0, 12.0, 13.0)]
    [s] = tr.summarize_log(tr.parse_log_lines(lines))
    assert s.source == "window" and not s.exact and s.parts == 3
    assert (s.n, s.p50, s.p95, s.max, s.over_slow) == (360, 15.0, 28.0, 55.0, 2)


def test_controllers_kept_apart_and_filtered(tmp_path):
    log = write(tmp_path, [win(10, 1.0, 2.0, 3.0, name="FollowPath"),
                           win(20, 10.0, 20.0, 30.0, name="FollowPathMPPI")])
    parsed = tr.summarize_log(tr.parse_log_lines(log.read_text().splitlines()))
    assert {s.name for s in parsed} == {"FollowPath", "FollowPathMPPI"}
    assert tr.main(["--log", str(log), "--controller", "FollowPath", "--max-p95", "2.5"]) == 0


def test_main_pass_fail_and_no_data(tmp_path, capsys):
    log = write(tmp_path, [total(400, 12.6, 22.0, 40.0, over=0)])
    assert tr.main(["--log", str(log), "--max-p95", "25", "--max-over-slow", "0"]) == 0
    out = capsys.readouterr().out
    assert "check p95<=25: 22 PASS" in out and "RESULT PASS" in out

    assert tr.main(["--log", str(log), "--max-p95", "20", "--max-ms", "50"]) == 1
    out = capsys.readouterr().out
    assert "check p95<=20: 22 FAIL" in out and "check max<=50: 40 PASS" in out
    assert "RESULT FAIL" in out

    # 기준이 없으면 요약만
    assert tr.main(["--log", str(log)]) == 0
    assert "RESULT" not in capsys.readouterr().out

    empty = write(tmp_path, ["nothing here"], "empty.log")
    assert tr.main(["--log", str(empty), "--max-p95", "25"]) == 2


def test_script_help_runs_from_checkout():
    r = subprocess.run([sys.executable, str(TOOLS / "mppi_timing" / "timing_report.py"), "-h"],
                       capture_output=True, text=True, cwd=TOOLS.parent)
    assert r.returncode == 0, r.stderr


def test_bag_compute_ms_topic(tmp_path):
    rosbag2_py = pytest.importorskip("rosbag2_py")
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Float32

    uri = tmp_path / "bag"
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    for i, topic in enumerate(["/FollowPathMPPI/compute_ms", "/other"]):
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=i, name=topic, type="std_msgs/msg/Float32", serialization_format="cdr"))
    for i, v in enumerate([float(x) for x in range(1, 21)] + [70.0]):
        writer.write("/FollowPathMPPI/compute_ms", serialize_message(Float32(data=v)), i * 50_000_000)
        writer.write("/other", serialize_message(Float32(data=999.0)), i * 50_000_000)
    del writer

    samples = tr.read_bag_samples(uri)
    assert list(samples) == ["/FollowPathMPPI/compute_ms"]
    assert tr.main(["--bag", str(uri), "--controller", "FollowPathMPPI", "--slow-ms", "50",
                    "--max-p95", "20", "--max-over-slow", "0"]) == 1
    s = tr.summarize_samples("t", samples["/FollowPathMPPI/compute_ms"], 50.0)
    assert (s.n, s.p50, s.p95, s.max, s.over_slow) == (21, 11.0, 20.0, 70.0, 1)
