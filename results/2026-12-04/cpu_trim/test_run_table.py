"""run_table.py의 셈 시험. ROS 없이 표본만 넣는다.
  python3 -m pytest -q results/2026-12-04/cpu_trim/test_run_table.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_table as rt  # noqa: E402

LOG = """[component_container_isolated-9] [WARN] [1796296484.50] [pode2.controller_server]: Control loop missed its desired rate of 20.0000 Hz. Current loop rate is 18.2 Hz.
[component_container_isolated-9] [INFO] [1796296485.00] [pode2.controller_server]: Passing new path to controller.
[component_container_isolated-9] [WARN] [1796296486.25] [pode2.controller_server]: Control loop missed its desired rate of 20.0000 Hz. Current loop rate is 12.9 Hz.
[component_container_isolated-9] [WARN] [1796296520.00] [pode2.controller_server]: Control loop missed its desired rate of 20.0000 Hz. Current loop rate is 17.0 Hz.
""".splitlines()


def test_missed_times_reads_only_the_warning_lines():
    assert rt.missed_times(LOG) == [1796296484.50, 1796296486.25, 1796296520.00]


def test_windows_group_plan_stamps_and_pad_both_ends():
    plans = [100.0, 101.0, 102.0, 150.0, 151.0]
    assert rt.windows(plans) == [(99.0, 103.0), (149.0, 152.0)]
    assert rt.windows([]) == []
    assert rt.windows([7.0]) == [(6.0, 8.0)]


def test_count_in_counts_inside_windows_only():
    wins = [(1796296478.0, 1796296492.0)]
    assert rt.count_in(rt.missed_times(LOG), wins) == 2
    assert rt.count_in(rt.missed_times(LOG), []) == 0


def _frame(t, polkit, sshd=0.0):
    return {"t": t, "idle": 50.0, "procs": {(1, "polkitd"): polkit, (2, "sshd"): sshd, (3, "bringup"): 30.0}}


def test_bursts_count_seconds_and_groups_in_the_window():
    fr = [_frame("20:14:00", 0), _frame("20:14:28", 9, 3), _frame("20:14:29", 20), _frame("20:14:30", 4.9),
          _frame("20:14:45", 7.5), _frame("20:14:46", 18.1, 2), _frame("20:15:02", 5.0), _frame("20:16:40", 30)]
    b = rt.bursts(fr, "20:14:12", "20:16:06")
    assert b["seconds"] == 5 and b["groups"] == ["20:14:28", "20:14:45", "20:15:02"]
    assert b["gaps_s"] == [17, 17] and b["sshd_seconds"] == 2


def test_run_log_times_and_throttle():
    lines = ["20:13:13 throttle 시작: throttled=0x0 temp=51.6'C ",
             "20:14:12 == 관제 시작(작업공간 /x). 20 s 뒤 주문 R-001.",
             "20:16:07 Ctrl+C",
             "20:16:53 throttle 끝: throttled=0x0 temp=64.7'C "]
    r = rt.run_log(lines)
    assert r == {"from": "20:14:12", "to": "20:16:06", "throttle_start": "0x0 51.6", "throttle_end": "0x0 64.7"}


def test_run_log_without_ctrl_c_has_no_window():
    assert rt.run_log(["20:14:12 == 관제 시작(작업공간 /x)"])["to"] is None


def test_missed_all_counts_lines_without_a_stamp_too():
    lines = LOG + ["Control loop missed its desired rate of 20.0000 Hz. Current loop rate is 9 Hz."]
    assert rt.missed_all(lines) == 4 and len(rt.missed_times(lines)) == 3


def test_compute_row_judges_on_unrounded_values():
    vals = [10.0] * 94 + [25.004] * 6
    row = rt.compute_row(vals)
    assert row["n"] == 100 and row["p95"] == 25.004 and row["p95_ok"] is False and row["over50"] == 0 and row["over_ok"] is True
    row = rt.compute_row([10.0] * 94 + [25.0004] * 6)
    assert row["p95"] == 25.0 and row["p95_ok"] is False
    row = rt.compute_row([10.0] * 99 + [50.0])
    assert row["p95_ok"] is True and row["over_ok"] is True
    row = rt.compute_row([10.0] * 99 + [50.01])
    assert row["over50"] == 1 and row["over_ok"] is False
    assert rt.compute_row([]) == {"n": 0}
