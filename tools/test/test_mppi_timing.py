"""mppi_timing/timing_report: 합성 로그와 (ROS가 있으면) 합성 bag으로 요약과 판정을 시험한다."""
import subprocess
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS / "mppi_timing"))

import timing_report as tr  # noqa: E402

HEAD = "[controller_server-6] [INFO] [1764570000.123456789] [controller_server]: "


def win(n, p50, p95, mx, total_n, over=0, name="FollowPathMPPI", window_s=10.0):
    """창 줄. total_n은 configure 이후 누적 호출 수."""
    return (f"{HEAD}timing {name}: n={n} p50={p50:.2f} p95={p95:.2f} max={mx:.2f} "
            f"over_slow={over} window_s={window_s:.1f} slow_ms=50.0 total_n={total_n}")


def total(n, p50, p95, mx, over=0, name="FollowPathMPPI"):
    return (f"{HEAD}timing_total {name}: n={n} p50={p50:.2f} p95={p95:.2f} max={mx:.2f} "
            f"over_slow={over} span_s=120.0 slow_ms=50.0")


def write(tmp_path, lines, name="launch.log"):
    p = tmp_path / name
    p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return p


def one(*files):
    """파일(줄 목록)들에서 controller 하나의 요약."""
    summaries, incomplete, no_data = tr.summarize_logs(list(files))
    assert len(summaries) == 1, (summaries, incomplete, no_data)
    return summaries[0]


def test_nearest_rank_matches_plugin():
    assert tr.nearest_rank(0.95, 20) == 19
    assert tr.nearest_rank(0.50, 20) == 10
    assert tr.nearest_rank(0.50, 1) == 1
    assert tr.nearest_rank(0.95, 200) == 190
    assert tr.nearest_rank(0.5, 0) == 0


def test_samples_exact_percentiles():
    s = tr.summarize_samples("/FollowPathMPPI/compute_ms", list(range(20, 0, -1)), 15.0)
    assert (s.n, s.p50, s.p95, s.max, s.over_slow) == (20, 10, 19, 20, 5)
    assert s.exact and s.pad == 0.0
    assert tr.summarize_samples("x", [], 50.0) is None


def test_single_total_line_is_used_over_windows_and_is_not_exact():
    s = one(["noise line",
             win(200, 12.3, 20.1, 31.0, total_n=200),
             win(200, 13.0, 25.0, 40.0, total_n=400),
             total(400, 12.6, 22.0, 40.0)])
    assert s.source == "total"
    assert not s.exact  # 히스토그램 근삿값과 소수 둘째 자리 반올림
    assert s.parts == 1
    assert (s.n, s.p50, s.p95, s.max, s.over_slow, s.slow_ms) == (400, 12.6, 22.0, 40.0, 0, 50.0)


def test_later_total_supersedes_earlier_in_same_run():
    # deactivate → activate → deactivate: 같은 configure 안의 누적
    s = one([win(100, 10.0, 15.0, 20.0, total_n=100), total(120, 10.0, 15.0, 20.0),
             win(30, 11.0, 18.0, 30.0, total_n=150, over=0), total(150, 11.0, 18.0, 30.0)])
    assert (s.n, s.p95, s.parts) == (150, 18.0, 1)


def test_total_reset_combines_segments_as_upper_bound():
    # n이 줄면 다시 configure된 것: 두 실행을 합친다
    s = one([total(300, 11.0, 18.0, 30.0, over=1), total(50, 14.0, 21.0, 60.0, over=2)])
    assert not s.exact and s.parts == 2
    assert (s.n, s.p50, s.p95, s.max, s.over_slow) == (350, 14.0, 21.0, 60.0, 3)


def test_windows_only_gives_upper_bound():
    s = one([win(200, 12.0, 20.0, 31.0, total_n=200), win(150, 15.0, 28.0, 55.0, 350, over=2),
             win(10, 11.0, 12.0, 13.0, total_n=360)])
    assert s.source == "window" and not s.exact and s.parts == 3
    assert (s.n, s.p50, s.p95, s.max, s.over_slow) == (360, 15.0, 28.0, 55.0, 2)


# ---- 지적 1: 파일마다 실행을 나눈다 ----

def test_two_files_each_ending_with_total_are_both_counted():
    s = one([total(100, 10.0, 15.0, 70.0, over=1)], [total(200, 11.0, 16.0, 30.0, over=0)])
    assert (s.n, s.over_slow, s.max, s.parts) == (300, 1, 70.0, 2)


def test_two_files_via_main(tmp_path, capsys):
    a = write(tmp_path, [total(100, 10.0, 15.0, 70.0, over=1)], "a.log")
    b = write(tmp_path, [total(200, 11.0, 16.0, 30.0, over=0)], "b.log")
    assert tr.main(["--log", str(a), str(b), "--max-over-slow", "0"]) == 1
    assert "n=300" in capsys.readouterr().out


# ---- 지적 2: 누적 줄 없이 끊긴 실행의 창 줄도 쓴다 ----

def test_run_without_total_after_clean_run_is_kept():
    s = one([win(100, 10.0, 15.0, 20.0, total_n=100), total(100, 10.0, 15.0, 20.0),
             # 다시 configure된 실행: 누적 줄 없이 끊김
             win(50, 30.0, 80.0, 90.0, total_n=50, over=3)])
    assert (s.n, s.over_slow, s.max, s.p95, s.parts) == (150, 3, 90.0, 80.0, 2)


def test_new_run_detected_even_when_total_n_grows():
    # 새 실행의 첫 창은 total_n - n = 0: 앞 누적(200)보다 작으니 새 실행
    s = one([win(100, 10.0, 15.0, 20.0, total_n=100), win(100, 10.0, 15.0, 20.0, total_n=200),
             win(250, 12.0, 16.0, 25.0, total_n=250)])
    assert (s.n, s.parts) == (450, 3)


def test_windows_after_last_total_in_same_run_are_added():
    # 다시 activate한 뒤 누적 줄 없이 끊김: 누적 줄 + 그 뒤 창
    s = one([win(100, 10.0, 15.0, 20.0, total_n=100), total(120, 10.0, 15.0, 20.0),
             win(30, 11.0, 18.0, 95.0, total_n=150, over=2)])
    assert (s.n, s.over_slow, s.max, s.parts) == (150, 2, 95.0, 2)


def test_old_window_line_without_total_n_is_incomplete():
    old = (f"{HEAD}timing FollowPathMPPI: n=200 p50=12.30 p95=20.10 max=31.00 "
           "over_slow=0 window_s=10.0 slow_ms=50.0")
    summaries, incomplete, no_data = tr.summarize_logs([[old]])
    assert summaries == [] and incomplete == {"FollowPathMPPI": 1}
    assert no_data == ["FollowPathMPPI"]


# ---- 지적 3: 잘린 줄은 쓰지 않는다 ----

def test_truncated_lines_are_skipped_and_counted():
    cut = f"{HEAD}timing_total FollowPathMPPI: n=100"
    summaries, incomplete, no_data = tr.summarize_logs(
        [[cut, total(50, 10.0, 15.0, 20.0)], [f"{HEAD}timing Other: n=5 p50=1.00"]])
    assert [s.n for s in summaries] == [50]
    assert incomplete == {"FollowPathMPPI": 1, "Other": 1}
    assert no_data == ["Other"]


def test_only_truncated_lines_is_no_data(tmp_path, capsys):
    log = write(tmp_path, [f"{HEAD}timing_total FollowPathMPPI: n=100"])
    assert tr.main(["--log", str(log), "--max-p95", "25"]) == 2
    out = capsys.readouterr().out
    assert "incomplete" in out and "RESULT PASS" not in out


@pytest.mark.parametrize("cut", [f"{HEAD}timing Other: ", f"{HEAD}timing Other:"])
def test_line_cut_right_after_name_is_incomplete(tmp_path, cut):
    log = write(tmp_path, [total(400, 12.6, 22.0, 40.0), cut])
    _, incomplete, no_data = tr.summarize_logs([log.read_text().splitlines()])
    assert incomplete == {"Other": 1} and no_data == ["Other"]
    assert tr.main(["--log", str(log), "--max-p95", "25"]) == 2


def test_lines_read_at_warn_level(tmp_path):
    # 실물 launch는 log_level warn: summary_level warn이면 줄 머리가 [WARN]
    warn = HEAD.replace("[INFO]", "[WARN]")
    lines = [win(100, 10.0, 15.0, 20.0, total_n=100).replace(HEAD, warn),
             total(130, 10.0, 16.0, 25.0).replace(HEAD, warn),
             win(40, 11.0, 17.0, 90.0, total_n=40, over=2).replace(HEAD, warn)]
    assert all("[WARN]" in line for line in lines)
    log = write(tmp_path, lines)
    s = one(log.read_text().splitlines())
    assert (s.n, s.over_slow, s.max, s.parts) == (170, 2, 90.0, 2)
    assert tr.main(["--log", str(log), "--max-over-slow", "2"]) == 0


def test_zero_call_total_is_no_data(tmp_path):
    log = write(tmp_path, [total(0, 0.0, 0.0, 0.0)])
    assert tr.main(["--log", str(log), "--max-p95", "25"]) == 2


def test_controller_without_data_makes_exit_2_unless_filtered_out(tmp_path):
    log = write(tmp_path, [total(400, 12.6, 22.0, 40.0), f"{HEAD}timing Other: n=5"])
    assert tr.main(["--log", str(log), "--max-p95", "25"]) == 2
    assert tr.main(["--log", str(log), "--controller", "FollowPathMPPI", "--max-p95", "25"]) == 0


# ---- 지적 4: 로그 값은 반올림 반 단위를 더해 판정한다 ----

def test_log_values_checked_with_rounding_pad(tmp_path, capsys):
    log = write(tmp_path, [total(400, 12.6, 22.0, 40.0)])
    assert tr.main(["--log", str(log), "--max-ms", "40"]) == 1  # 40.00은 40.005까지일 수 있다
    assert "check max<=40: 40.005 FAIL" in capsys.readouterr().out
    assert tr.main(["--log", str(log), "--max-ms", "40.01", "--max-p95", "22.005"]) == 0


def test_rounding_pad_follows_printed_decimals():
    line = f"{HEAD}timing_total X: n=10 p50=1.2 p95=3.4 max=5.6 over_slow=0 span_s=1.0 slow_ms=50.0"
    s = one([line])
    assert s.pad == pytest.approx(0.05)


def test_bag_values_are_checked_without_pad():
    s = tr.summarize_samples("t", [40.0], 50.0)
    args = tr.build_parser().parse_args(["--bag", "x", "--max-ms", "40"])
    assert tr.check(s, args) == [("max", 40.0, 40.0, True)]


# ---- 출력과 종료 코드 ----

def test_controllers_kept_apart_and_filtered(tmp_path):
    log = write(tmp_path, [win(10, 1.0, 2.0, 3.0, total_n=10, name="FollowPath"),
                           win(20, 10.0, 20.0, 30.0, total_n=20, name="FollowPathMPPI")])
    summaries, _, _ = tr.summarize_logs([log.read_text().splitlines()])
    assert {s.name for s in summaries} == {"FollowPath", "FollowPathMPPI"}
    assert tr.main(["--log", str(log), "--controller", "FollowPath", "--max-p95", "2.5"]) == 0


def test_main_pass_fail_and_no_data(tmp_path, capsys):
    log = write(tmp_path, [total(400, 12.6, 22.0, 40.0, over=0)])
    assert tr.main(["--log", str(log), "--max-p95", "25", "--max-over-slow", "0"]) == 0
    out = capsys.readouterr().out
    assert "check p95<=25: 22.005 PASS" in out and "RESULT PASS" in out
    assert "exact=no" in out

    assert tr.main(["--log", str(log), "--max-p95", "20", "--max-ms", "50"]) == 1
    out = capsys.readouterr().out
    assert "check p95<=20: 22.005 FAIL" in out and "check max<=50: 40.005 PASS" in out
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
    assert s.exact


def _bag(path, topics):
    """{토픽: [값]}로 mcap bag을 쓴다(빈 목록이면 토픽만)."""
    rosbag2_py = pytest.importorskip("rosbag2_py")
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Float32

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    for i, topic in enumerate(topics):
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=i, name=topic, type="std_msgs/msg/Float32", serialization_format="cdr"))
    for topic, values in topics.items():
        for k, v in enumerate(values):
            writer.write(topic, serialize_message(Float32(data=v)), (k + 1) * 50_000_000)
    del writer
    return path


def test_empty_bag_topic_is_no_data(tmp_path):
    uri = _bag(tmp_path / "bag", {"/FollowPath/compute_ms": [1.0, 2.0],
                                  "/FollowPathMPPI/compute_ms": []})
    assert tr.main(["--bag", str(uri), "--max-p95", "25"]) == 2
    assert tr.main(["--bag", str(uri), "--controller", "FollowPath", "--max-p95", "25"]) == 0


def test_bag_data_clears_log_no_data(tmp_path):
    log = write(tmp_path, [f"{HEAD}timing_total FollowPathMPPI: n=100"])
    uri = _bag(tmp_path / "bag", {"/FollowPathMPPI/compute_ms": [1.0, 2.0]})
    assert tr.main(["--log", str(log), "--bag", str(uri), "--max-p95", "25"]) == 0


def test_log_data_clears_empty_bag_topic(tmp_path):
    log = write(tmp_path, [total(400, 12.6, 22.0, 40.0, name="FollowPath")])
    uri = _bag(tmp_path / "bag", {"/FollowPath/compute_ms": []})
    assert tr.main(["--log", str(log), "--bag", str(uri), "--max-p95", "25"]) == 0


# ---- visualize 진단 판은 따로 보고하고 판정에서 뺀다 ----
VIZ_LINE = "real_pode: mppi_visualize on"


def test_visualize_log_is_reported_apart_and_not_checked(tmp_path, capsys):
    good = write(tmp_path, [total(100, 10.0, 20.0, 30.0)], "good.log")
    viz = write(tmp_path, [VIZ_LINE, total(100, 60.0, 90.0, 120.0)], "viz.log")
    assert tr.main(["--log", str(good), str(viz), "--max-p95", "40"]) == 0
    out = capsys.readouterr().out
    assert out.count("visualize=yes") == 1 and "not checked" in out
    assert "PASS" in out and "RESULT PASS" in out and "FAIL" not in out


def test_visualize_log_does_not_mix_into_the_checked_run(tmp_path, capsys):
    good = write(tmp_path, [total(100, 10.0, 20.0, 30.0)], "good.log")
    viz = write(tmp_path, [VIZ_LINE, total(100, 60.0, 90.0, 120.0)], "viz.log")
    tr.main(["--log", str(good), str(viz)])
    lines = [x for x in capsys.readouterr().out.splitlines() if x.startswith("FollowPathMPPI")]
    assert len(lines) == 2 and "n=100 p50=10.00" in lines[0] and "n=100 p50=60.00" in lines[1]


def test_only_visualize_log_gives_no_verdict(tmp_path, capsys):
    viz = write(tmp_path, [VIZ_LINE, total(100, 60.0, 90.0, 120.0)], "viz.log")
    assert tr.main(["--log", str(viz), "--max-p95", "40"]) == 2
    assert "RESULT NO_DATA" in capsys.readouterr().out


def test_log_without_the_mark_is_checked_as_before(tmp_path, capsys):
    p = write(tmp_path, [total(100, 60.0, 90.0, 120.0)])
    assert tr.main(["--log", str(p), "--max-p95", "40"]) == 1
    assert "visualize" not in capsys.readouterr().out


def _write_bag(tmp_path, topics):
    rosbag2_py = pytest.importorskip("rosbag2_py")
    from nav_msgs.msg import Path as PathMsg
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Float32

    uri = tmp_path / "bag"
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    kinds = {"std_msgs/msg/Float32": Float32(data=5.0), "nav_msgs/msg/Path": PathMsg()}
    for i, (topic, kind) in enumerate(topics):
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=i, name=topic, type=kind, serialization_format="cdr"))
        writer.write(topic, serialize_message(kinds[kind]), 1)
    del writer
    return uri


def test_bag_with_visualize_topics_is_diagnostic(tmp_path, capsys):
    uri = _write_bag(tmp_path, [("/pode1/FollowPathMPPI/compute_ms", "std_msgs/msg/Float32"),
                                ("/pode1/transformed_global_plan", "nav_msgs/msg/Path")])
    assert tr.bag_visualize(uri)
    assert tr.main(["--bag", str(uri), "--max-p95", "1"]) == 2
    out = capsys.readouterr().out
    assert "visualize=yes" in out and "FAIL" not in out


def test_bag_without_visualize_topics_is_checked(tmp_path, capsys):
    uri = _write_bag(tmp_path, [("/pode1/FollowPathMPPI/compute_ms", "std_msgs/msg/Float32")])
    assert not tr.bag_visualize(uri)
    assert tr.main(["--bag", str(uri), "--max-p95", "1"]) == 1
    assert "visualize" not in capsys.readouterr().out


def test_a_declared_visualize_bag_is_diagnostic_without_the_topics(tmp_path, capsys):
    uri = _write_bag(tmp_path, [("/pode1/FollowPathMPPI/compute_ms", "std_msgs/msg/Float32")])
    assert tr.main(["--viz-bag", str(uri), "--max-p95", "1"]) == 2
    out = capsys.readouterr().out
    assert "visualize=yes" in out and "FAIL" not in out


def test_diagnostic_data_does_not_clear_missing_checked_data(tmp_path, capsys, monkeypatch):
    (tmp_path / "judge").mkdir()
    (tmp_path / "viz").mkdir()
    topic = "/pode1/FollowPathMPPI/compute_ms"
    empty = _write_bag(tmp_path / "judge", [(topic, "std_msgs/msg/Float32")])
    viz = _write_bag(tmp_path / "viz", [(topic, "std_msgs/msg/Float32")])
    real = tr.read_bag_samples
    # 판정용 bag은 토픽만 있고 값이 없는 경우
    monkeypatch.setattr(tr, "read_bag_samples", lambda bag, t=None: (
        {topic: []} if str(bag) == str(empty) else real(bag, t)))
    assert tr.main(["--bag", str(empty), "--viz-bag", str(viz)]) == 2
    assert "RESULT NO_DATA" in capsys.readouterr().out


def test_an_empty_diagnostic_bag_does_not_change_the_checked_result(tmp_path, capsys, monkeypatch):
    (tmp_path / "judge").mkdir()
    (tmp_path / "viz").mkdir()
    topic = "/pode1/FollowPathMPPI/compute_ms"
    judge = _write_bag(tmp_path / "judge", [(topic, "std_msgs/msg/Float32")])
    empty_viz = _write_bag(tmp_path / "viz", [(topic, "std_msgs/msg/Float32")])
    real = tr.read_bag_samples
    monkeypatch.setattr(tr, "read_bag_samples", lambda bag, t=None: (
        {topic: []} if str(bag) == str(empty_viz) else real(bag, t)))
    assert tr.main(["--bag", str(judge), "--viz-bag", str(empty_viz), "--max-p95", "10"]) == 0
    out = capsys.readouterr().out
    assert "(diagnostic run)" in out and "RESULT PASS" in out
