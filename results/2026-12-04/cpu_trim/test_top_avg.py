"""top_avg.py 시험(가짜 top 기록)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import top_avg  # noqa: E402

HDR = "    PID USER      PR  NI    VIRT    RES    SHR S  %CPU  %MEM     TIME+ COMMAND"


def _frame(t, idle, rows):
    out = [f"top - {t} up 5 min,  4 users,  load average: 0.59, 0.67, 0.37",
           f"%Cpu(s): 20.3 us, 28.8 sy,  0.0 ni, {idle} id,  0.0 wa,  0.0 hi,  0.0 si,  0.0 st ", "", HDR]
    out += [f"   {pid} pinky     20   0   15996   5120   3072 S  {pct}   0.1   0:00.09 {name}"
            for pid, name, pct in rows]
    return out


def test_first_frame_is_dropped_and_missing_processes_count_as_zero():
    lines = (_frame("10:00:00", 0.0, [(1, "boot", 99.0)])
             + _frame("10:00:01", 50.0, [(10, "python3", 20.0), (11, "kworker/u8:0-events", 4.0)])
             + _frame("10:00:02", 30.0, [(10, "python3", 10.0)])
             + _frame("10:00:03", 0.0, [(10, "python3", 90.0)]))
    s = top_avg.summarize(top_avg.frames(lines), "10:00:01", "10:00:02")
    assert s["n"] == 2 and (s["first"], s["last"]) == ("10:00:01", "10:00:02")
    assert s["busy_mean"] == 60.0 and s["busy_p95"] == 70.0
    assert s["procs"] == [(15.0, 10, "python3"), (2.0, 11, "kworker/u8:0-events")]


def test_empty_window_is_none():
    lines = _frame("10:00:00", 0.0, []) + _frame("10:00:01", 50.0, [])
    assert top_avg.summarize(top_avg.frames(lines), "11:00:00", "11:00:01") is None
