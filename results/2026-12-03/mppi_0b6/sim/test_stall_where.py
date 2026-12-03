"""stall_where.py 시험."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stall_where as sw  # noqa: E402


def _track():
    # 0~5 s 0.1 m/s로 가고, 5~14 s 서 있고, 14~16 s 다시 간다
    out = []
    for k in range(161):
        t = k * 0.1
        x = 0.1 * min(t, 5.0) + 0.1 * max(0.0, t - 14.0)
        out.append((t, x, 0.0))
    return out


def test_longest_still_finds_the_standing_part():
    s = _track()
    i, j = sw.longest_still(s)
    assert s[i][0] < 5.0 and 4.5 <= s[i][0] and 14.0 <= s[j][0] < 14.6


def test_describe_reports_distance_left_and_mean_command():
    truth = [(t, t + 100.0, x, y) for t, x, y in _track()]
    cmds = [(100.0 + k * 0.05, 0.0 if 5.0 <= k * 0.05 < 14.0 else 0.1, 0.0) for k in range(320)]
    d = sw.describe(truth, cmds, 0.0, 16.0)
    assert 8.9 <= d["still_s"] <= 10.1 and 4.4 <= d["start_s"] <= 5.0
    assert abs(d["to_end_m"] - 0.2) < 0.06 and d["cmd_v_abs"] < 0.02 and d["cmd_w_abs"] == 0.0


def test_a_track_that_never_stops_gives_a_short_window():
    s = [(k * 0.1, 0.01 * k, 0.0) for k in range(100)]
    i, j = sw.longest_still(s)
    assert s[j][0] - s[i][0] < 0.6


def test_describe_reports_goal_distance_while_still_and_at_the_end():
    truth = [(t, t + 100.0, x, y) for t, x, y in _track()]
    d = sw.describe(truth, [], 0.0, 16.0, goal=(0.75, 0.0))
    assert abs(d["still_to_goal_m"] - 0.25) < 0.06 and abs(d["end_to_goal_m"] - 0.05) < 0.011
    assert "still_to_goal_m" not in sw.describe(truth, [], 0.0, 16.0)


def test_goal_arguments_are_parsed_per_leg():
    assert sw.goals(["to_e3=0.64,0.24", "to_oout=0.18,0.62"]) == {"to_e3": (0.64, 0.24), "to_oout": (0.18, 0.62)}
