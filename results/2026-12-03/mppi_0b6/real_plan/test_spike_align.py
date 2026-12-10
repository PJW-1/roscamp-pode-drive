"""spike_align.py 파서 · 시각 맞춤 시험. 파서 시험은 ROS 없이 돈다(bag 시험만 ROS가 있을 때)."""
import csv
import json
import shutil
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import spike_align as sa  # noqa: E402

KST = sa.tz_of(9)

LAUNCH = """\
[INFO] [launch]: All log files can be found below /home/pinky/.ros/log/2026-12-03-19-46-21-239944-raspi-30105
[INFO] [component_container_isolated-7]: process started with pid [30220]
[robot_state_publisher-1] [INFO] [1796294786.500000000] [pode2.robot_state_publisher]: Robot initialized
[bringup-4] [WARN] [1796294860.215906710] [pode2.pinky_bringup]: Failed to read motor data. Skipping update cycle.
[component_container_isolated-7] [WARN] [1796294863.985746106] [pode2.controller_server]: timing FollowPathMPPI_G: n=159 p50=14.96 p95=35.75 max=102.90 over_slow=3 window_s=10.0 slow_ms=50.0 total_n=160
[component_container_isolated-7] [WARN] [1796294876.050045962] [pode2.controller_server]: Optimizer fail to compute path
"""


def test_stamped_line_and_timing():
    p = sa.parse_stamped_line(LAUNCH.splitlines()[4])
    assert p["proc"] == "component_container_isolated-7" and p["lvl"] == "WARN"
    assert p["t"] == pytest.approx(1796294863.985746)
    assert p["node"] == "pode2.controller_server"
    w = sa.parse_timing(p["msg"])
    assert w == {"ctl": "FollowPathMPPI_G", "n": 159, "p50": 14.96, "p95": 35.75, "max": 102.9,
                 "over_slow": 3, "window_s": 10.0}
    # 프로세스 머리 없는 줄(bag 로그)
    b = sa.parse_stamped_line("[INFO] [1796294775.941120803] [rosbag2_recorder]: Starting recording to 'x'")
    assert b["proc"] == "" and b["msg"].startswith("Starting recording")
    assert sa.parse_stamped_line("[INFO] [launch]: All log files") is None


def test_launch_dir_time_and_read_launch(tmp_path):
    t = sa.parse_launch_dir_time(LAUNCH.splitlines()[0], KST)
    assert datetime.fromtimestamp(t, KST).strftime("%H:%M:%S.%f") == "19:46:21.239944"
    f = tmp_path / "launch.log"
    f.write_text(LAUNCH)
    start, first, events, windows = sa.read_launch(f, KST)
    assert start == pytest.approx(t)
    assert first == pytest.approx(1796294786.5)
    assert len(windows) == 1 and windows[0]["over_slow"] == 3
    cats = [e[1] for e in events]
    assert cats == ["log_other_node", "log_pinky_bringup", "timing_window", "log_controller_server"]


def test_fleet_out_and_jsonl(tmp_path):
    f = tmp_path / "fleet.out"
    f.write_text(
        "[INFO] [fleet_manager_node-1]: process started with pid [1]\n"
        "[fleet_manager_node-1] [INFO] [1796294851.161351724] [fleet_manager]: ORDER_SENT pode2-1: base to Q2\n"
        "[real_dock_wait_node-5] [INFO] [1796294891.817604579] [real_dock_wait]: pode2: dock WORK ok\n")
    ev = sa.read_fleet_out(f)
    assert ev[0] == (pytest.approx(1796294851.161352), "fleet", "ORDER_SENT pode2-1: base to Q2")
    assert ev[1][1] == "fleet_other"
    lines = [
        json.dumps({"recorded": True}),
        json.dumps({"t": 1.0, "in": "tick", "args": []}),
        json.dumps({"t": 2.0, "in": "on_robot_state", "args": ["pode2", 0, 0, 0, "IDLE", 60, "pode2"]}),
        json.dumps({"t": 3.0, "in": "on_robot_state", "args": ["pode2", 0, 0, 0, "IDLE", 60, "pode2"]}),
        json.dumps({"t": 4.0, "in": "on_robot_state", "args": ["pode2", 0, 0, 0, "MOVING", 60, "pode2"]}),
        json.dumps({"t": 5.0, "out": "EventOut", "code": "ZONE_GRANTED"}),
        json.dumps({"t": 6.0, "out": "MoveOrderCmd", "robot": "pode2"}),
        json.dumps({"t": 7.0, "in": "on_move_plan", "args": []}),
        json.dumps({"t": 8.0, "in": "on_move_feedback", "args": []}),
    ]
    assert sa.parse_fleet_jsonl(lines) == [(4.0, "robot_state", "pode2 IDLE->MOVING"),
                                           (6.0, "fleet_cmd", "MoveOrderCmd"),
                                           (7.0, "fleet_in", "on_move_plan")]


def test_run_log_line():
    ref = datetime(2026, 12, 3, 19, 0, 0, tzinfo=KST).timestamp()
    t, text = sa.parse_run_log_line("19:47:58 기록: MPPI 호출이 50 ms를 넘었다", ref, KST)
    assert t == datetime(2026, 12, 3, 19, 47, 58, tzinfo=KST).timestamp()
    assert text.startswith("기록")
    assert sa.parse_run_log_line("still alive after 20 s", ref, KST) is None


# ---- CPU 기록 ----
def write_cpu(path, n, goal_pct=None, others=None, first_proc=3):
    """board · proc · thread 줄을 1 s 간격으로 쓴다. goal_pct[i]는 짧게 사는 goal 스레드 %."""
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "kind", "pid", "tid", "name", "cpu_pct", "temp_c", "throttled"])
        for i in range(1, n + 1):
            t = f"{i:.2f}"
            if i >= first_proc:
                g = goal_pct[i - 1] if goal_pct else 0.0
                con = 50.0 + g
                fsm = 20.0
                w.writerow([t, "proc", 100, 100, "component_conta", con, "", ""])
                w.writerow([t, "proc", 200, 200, "pode_fsm_node", fsm, "", ""])
                w.writerow([t, "thread", 100, 101, "component_conta", 50.0, "", ""])
                if g:
                    w.writerow([t, "thread", 100, 150, "component_conta", g, "", ""])
                w.writerow([t, "thread", 200, 201, "pode_fsm_node", fsm, "", ""])
                o = others[i - 1] if others else 130.0
                board = (con + fsm + o) / 4
            else:
                board = 30.0
            w.writerow([t, "board", "", "", "", f"{board:.1f}", "60.0", "0x0"])


def test_cpu_csv_and_bounds(tmp_path):
    f = tmp_path / "cpu.csv"
    write_cpu(f, 10, first_proc=4)
    cpu = sa.read_cpu_csv(f)
    assert len(cpu["rows"]) == 10 and cpu["rows"][3][:2] == (3.0, 4.0)
    assert sa.proc_pct(cpu, 5.0, "component_conta") == 50.0
    assert sa.first_proc_row(cpu) == 3
    # 줄 4(t=4)의 앞 스냅숏 t=3에는 있었고 t=2에는 없었다
    lo, hi, notes = sa.cpu_bounds(cpu, launch_start=1000.0, first_stamp=1004.0, bag_start=997.5)
    assert lo == pytest.approx(997.5)  # max(1000 - 3, 997.5)
    assert hi == pytest.approx(1002.0)  # 1004 - 2
    assert len(notes) == 3
    assert sa.others_core(cpu, cpu["rows"][5]) == pytest.approx(130.0, abs=0.5)


def test_xcorr_finds_t0_from_goal_thread(tmp_path):
    n = 60
    true_t0 = 1000.3
    goal = [0.0] * n
    calls = []
    # 20~40 s에 goal 스레드가 돈다. 초마다 ms 합이 달라야 상관이 날카롭다
    for i in range(20, 40):
        ms_sum = 0.0
        for k in range(20):
            ms = 5.0 + ((i * 7 + k * 3) % 11) * (1 + (i % 4))
            calls.append((true_t0 + i - 1 + (k + 0.5) / 20, ms))
            ms_sum += ms
        goal[i - 1] = ms_sum / 10.0
    f = tmp_path / "cpu.csv"
    write_cpu(f, n, goal_pct=goal, first_proc=2)
    cpu = sa.read_cpu_csv(f)
    assert sa.goal_thread_keys(cpu) == {150}
    x = sa.xcorr_t0(cpu, calls, 998.0, 1003.0)
    assert x["r"] > 0.95
    assert x["t0"] == pytest.approx(true_t0, abs=0.15)
    assert x["band"][0] <= true_t0 <= x["band"][1]


def test_legs_and_bumps(tmp_path):
    calls = [(10.0 + 0.05 * k, 10.0) for k in range(40)] + [(14.0 + 0.05 * k, 10.0) for k in range(20)]
    # goal 창이 없으면 5 s 끊김까지 한 구간(회전 중 호출 없음)
    assert sa.legs_of(calls) == [(10.0, pytest.approx(14.95))]
    assert sa.legs_of(calls, goals=[(9.0, 12.5), (13.0, 20.0)]) == [
        (10.0, pytest.approx(11.95)), (14.0, pytest.approx(14.95))]
    assert sa.leg_at([(10.0, 14.95)], 12.0) == (0, 2.0)
    others = [130.0] * 40
    others[9] = others[10] = 230.0
    others[26] = 240.0
    f = tmp_path / "cpu.csv"
    write_cpu(f, 40, others=others, first_proc=2)
    cpu = sa.read_cpu_csv(f)
    med, groups = sa.others_bumps(cpu, 100.0, 50.0)
    assert med == pytest.approx(130.0, abs=0.5)
    assert [len(g) for g in groups] == [2, 1]
    assert groups[0][0][0] == pytest.approx(109.5)


# ---- top ----
TOP = """\
top - 19:47:40 up  1:02,  2 users,  load average: 3.10, 2.80, 2.10
Tasks: 180 total,   3 running, 177 sleeping,   0 stopped,   0 zombie
%Cpu(s): 61.2 us, 20.1 sy,  0.0 ni,  2.0 id,  0.5 wa,  0.0 hi, 16.2 si,  0.0 st
MiB Mem :   3792.0 total,   1200.0 free,   1500.0 used,   1092.0 buff/cache
MiB Swap:    100.0 total,    100.0 free,      0.0 used.   2100.0 avail Mem

    PID USER      PR  NI    VIRT    RES    SHR S  %CPU  %MEM     TIME+ COMMAND
  30220 pinky     20   0 1500000 200000  50000 S 120.0   5.3   2:13.11 component_conta
  31999 pinky     20   0   20000   8000   6000 R  60.0   0.2   0:00.40 sshd
  30222 pinky     20   0  900000 100000  40000 S  40.0   2.6   1:00.00 pode_fsm_node
     12 root      20   0       0      0      0 S  10.0   0.0   0:10.00 ksoftirqd/0
  30230 pinky     20   0  700000  90000  30000 S   8.0   2.4   0:30.00 ros2 bag record
  30231 pinky     20   0  700000  90000  30000 S   2.0   2.4   0:30.00 sllidar_node

top - 19:47:41 up  1:02,  2 users,  load average: 3.10, 2.80, 2.10
%Cpu(s): 40.0 us, 10.0 sy,  0.0 ni, 49.0 id,  0.0 wa,  0.0 hi,  1.0 si,  0.0 st

    PID USER      PR  NI    VIRT    RES    SHR S  %CPU  %MEM     TIME+ COMMAND
  30220 pinky     20   0 1500000 200000  50000 S  90.0   5.3   2:14.00 component_conta
"""


def test_parse_top_and_block_at():
    ref = datetime(2026, 12, 3, 19, 0, 0, tzinfo=KST).timestamp()
    blocks = sa.parse_top(TOP, ref, KST)
    assert len(blocks) == 2
    b = blocks[0]
    assert b["t"] == datetime(2026, 12, 3, 19, 47, 40, tzinfo=KST).timestamp()
    assert (b["us"], b["sy"], b["wa"], b["hi"], b["si"], b["id"]) == (61.2, 20.1, 0.5, 0.0, 16.2, 2.0)
    assert b["procs"][0] == (30220, "component_conta", 120.0)
    assert b["procs"][4] == (30230, "ros2 bag record", 8.0)  # 빈칸 든 명령 이름
    # 19:47:39.4는 머리줄 19:47:40 블록에 든다
    assert sa.top_block_at(blocks, b["t"] - 0.6) is b
    assert sa.top_block_at(blocks, b["t"] + 0.5) is blocks[1]
    assert sa.top_block_at(blocks, b["t"] + 30) is None


@pytest.mark.skipif(shutil.which("top") is None, reason="top 없음")
def test_parse_real_top_output():
    out = subprocess.run(["top", "-b", "-d", "1", "-n", "2", "-w", "512"], capture_output=True,
                         text=True, timeout=20, check=True).stdout
    blocks = sa.parse_top(out, datetime.now(KST).timestamp(), KST)
    assert len(blocks) == 2
    for b in blocks:
        assert {"us", "sy", "id", "wa", "hi", "si", "st"} <= set(b)
        assert b["procs"] and all(isinstance(p[2], float) for p in b["procs"])


# ---- 로봇 bag 없이: launch + cpu csv + top ----
def test_main_without_bag_uses_top(tmp_path):
    n = 40
    t0 = datetime(2026, 12, 3, 19, 46, 30, 400000, tzinfo=KST).timestamp()
    others = [130.0] * n
    others[14] = others[15] = 240.0
    con = [50.0 + (i * 37 % 23) * 3 for i in range(n)]  # 줄마다 다른 컨테이너 %
    cpu = tmp_path / "cpu.csv"
    write_cpu(cpu, n, goal_pct=[c - 50.0 for c in con], others=others, first_proc=2)
    lines = []
    for i in range(1, n + 1):
        stamp = datetime.fromtimestamp(t0 + i, KST)  # 줄 i의 간격 끝 = 그 블록 머리줄 초
        lines += [f"top - {stamp:%H:%M:%S} up 1:00,  1 user,  load average: 1, 1, 1",
                  "%Cpu(s): 50.0 us, 10.0 sy,  0.0 ni, 30.0 id,  1.0 wa,  0.0 hi,  9.0 si,  0.0 st", "",
                  "    PID USER      PR  NI    VIRT    RES    SHR S  %CPU  %MEM     TIME+ COMMAND",
                  f"  100 pinky     20   0 1 1 1 S {con[i - 1]:.1f}   1.0   0:01.00 component_conta",
                  f"  300 pinky     20   0 1 1 1 S {others[i - 1] - 100:.1f}   1.0   0:01.00 sshd", ""]
    top = tmp_path / "top.txt"
    top.write_text("\n".join(lines))
    launch = tmp_path / "launch.log"
    launch.write_text(
        "[INFO] [launch]: All log files can be found below /home/pinky/.ros/log/"
        f"{datetime.fromtimestamp(t0 + 1.2, KST):%Y-%m-%d-%H-%M-%S}-000000-raspi-1\n"
        f"[a-1] [INFO] [{t0 + 1.8:.6f}] [pode2.robot_state_publisher]: Robot initialized\n")
    out = tmp_path / "out"
    assert sa.main(["--run", "x", "--cpu", str(cpu), "--launch", str(launch), "--top", str(top),
                    "--out", str(out)]) == 0
    m = json.loads((out / "mapping.json").read_text())
    assert m["calls_source"] == "없음"
    assert m["top_align"]["r"] > 0.9
    assert m["method"] == "top 맞춤" and abs(m["t0"] - t0) <= 1.0
    rows = list(csv.DictReader((out / "spikes.csv").open()))
    assert rows == []  # 97 % 넘은 초 없음
    assert len(m["bumps"]["groups"]) == 1
    assert "others_bump" in (out / "events.csv").read_text()
    assert "compute_ms 호출 시각이 없다" in (out / "summary.md").read_text()


# ---- PC bag만(ROS 있을 때) ----
def _ros():
    try:
        import rosbag2_py  # noqa: F401
        from std_msgs.msg import Float32  # noqa: F401
        return True
    except ImportError:
        return False


@pytest.mark.skipif(not _ros(), reason="ROS(rosbag2_py) 없음")
def test_main_with_pc_bag_only(tmp_path):
    import rosbag2_py
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Float32
    base = 1796294830.0
    bag = tmp_path / "pcbag"
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    topic = "/pode2/FollowPathMPPI_G/compute_ms"
    w.create_topic(rosbag2_py.TopicMetadata(0, topic, "std_msgs/msg/Float32", "cdr"))
    calls = [(base + 10 + 0.05 * k, 12.0 if k != 30 else 80.0) for k in range(100)]
    for t, ms in calls:
        w.write(topic, serialize_message(Float32(data=ms)), int(t * 1e9))
    del w
    cpu = tmp_path / "cpu.csv"
    write_cpu(cpu, 30, first_proc=2)
    out = tmp_path / "out"
    assert sa.main(["--run", "y", "--cpu", str(cpu), "--pc-bag", str(bag), "--t0", str(base),
                    "--out", str(out)]) == 0
    rows = list(csv.DictReader((out / "spikes.csv").open()))
    assert [r["kind"] for r in rows] == ["call"]
    assert float(rows[0]["value"]) == pytest.approx(80.0)
    assert float(rows[0]["t_in_leg_s"]) == pytest.approx(1.5, abs=0.01)
    assert "PC bag" in json.loads((out / "mapping.json").read_text())["calls_source"]
