"""aisle_stand.py 시험. 묶기·이벤트 읽기는 순수 시험, 통합 시험은 파일이 있을 때만(WSL)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
import aisle_stand as a  # noqa: E402

BOX = (0.30, 0.05, 1.95, 0.33)
IN = (1.0, 0.2)
OUT = (0.5, 0.4)


def adm(t, why="", pos=IN, kind="back"):
    return (t, kind, "E-1", why, pos[0], pos[1])


def test_ended_by_admit():
    eps = a.group_episodes([adm(10, "x"), adm(11, "x"), adm(12.5, "y"), adm(13)], [], BOX)
    assert len(eps) == 1
    e = eps[0]
    assert (e["start"], e["end"], e["duration"], e["open"]) == (10, 13, 3, False)
    assert e["ended_by"] == "admitted" and e["in_region"]
    assert [(r["why"], r["first"], r["last"]) for r in e["reasons"]] == [("x", 10, 11), ("y", 12.5, 12.5)]


def test_ended_by_command():
    eps = a.group_episodes([adm(10, "x"), adm(11, "x"), adm(12, "x")], [11.5], BOX, 100)
    assert [(e["start"], e["end"], e["ended_by"]) for e in eps] == [
        (10, 11.5, "command"), (12, 100, "end_of_record")]


def test_command_at_same_time_comes_after_admit():
    # 233.74의 거절 뒤 같은 호출에서 명령이 나가면, 그 거절은 앞 구간에 속한다
    eps = a.group_episodes([adm(10, "x"), adm(11, "x"), adm(12.5, "x"), adm(13)], [11, 12.5], BOX)
    assert [(e["start"], e["end"]) for e in eps] == [(10, 11), (12.5, 12.5)]


def test_command_after_last_refusal():
    eps = a.group_episodes([adm(10, "x"), adm(11, "x")], [12.0], BOX)
    assert eps[0]["end"] == 12.0 and not eps[0]["open"]


def test_a_gap_between_refusals_does_not_end_the_stand():
    # 명령 없이는 청소 로봇이 서 있다(r6pk0 2.06 s 틈): 한 구간으로 잰다
    eps = a.group_episodes([adm(10, "x"), adm(11, "x"), adm(13.5, "y"), adm(30, "y"), adm(31)], [], BOX)
    assert len(eps) == 1
    assert (eps[0]["start"], eps[0]["end"], eps[0]["ended_by"], eps[0]["duration"]) == (10, 31, "admitted", 21)


def test_open_at_end():
    eps = a.group_episodes([adm(10, "x"), adm(11, "x")], [], BOX)
    assert eps[0]["open"] and eps[0]["ended_by"] == "end_of_record" and eps[0]["duration"] == 1
    eps = a.group_episodes([adm(10, "x"), adm(11, "x")], [], BOX, record_end=20)
    assert eps[0]["open"] and eps[0]["end"] == 20 and eps[0]["duration"] == 10


def test_reasons_order_and_repeat():
    eps = a.group_episodes([adm(1, "a"), adm(2, "b"), adm(3, "a"), adm(4)], [], BOX)
    assert [r["why"] for r in eps[0]["reasons"]] == ["a", "b", "a"]


def test_region():
    eps = a.group_episodes([adm(1, "a", OUT), adm(2), adm(5, "a", IN), adm(6)], [], BOX)
    assert [e["in_region"] for e in eps] == [False, True]
    assert (eps[0]["x"], eps[0]["y"]) == OUT


def test_admit_only_makes_no_episode():
    assert a.group_episodes([adm(1), adm(2)], [], BOX) == []


def test_parse_events():
    entries = [
        {"t": 1, "out": "EventOut", "code": "CLEAN_LAP_START", "detail": "lap 1", "robot": "pode3"},
        {"t": 2, "out": "EventOut", "code": "CLEAN_LINE_DEFERRED", "detail": "line 4 (1): x", "robot": "pode3"},
        {"t": 3, "out": "EventOut", "code": "CLEAN_LINE_DEFERRED", "detail": "line 5 (aisle): y", "robot": "pode3"},
        {"t": 4, "out": "EventOut", "code": "CLEAN_LINE_SKIPPED", "detail": "z", "robot": "pode3"},
        {"t": 5, "out": "EventOut", "code": "CLEAN_STUCK", "detail": "s", "robot": "pode3"},
        {"t": 9, "out": "EventOut", "code": "CLEAN_LAP_DONE", "robot": "pode3",
         "detail": "lap 1 in 376.2 s: 13/14 lines, 1 deferrals, skipped [3], 0 gaps"},
        {"t": 70.3, "out": "ReportOrderCmd", "status": "SHIPPED"},
        {"t": 90.0, "out": "ReportOrderCmd", "status": "SHIPPED"},
        {"t": 95.0, "out": "ReportOrderCmd", "status": "HELD"},
    ]
    r = a.parse_events(entries, "pode3")
    assert r["first_lap_start_t"] == 1
    assert (r["line_deferred_count"], r["line_deferred_aisle_count"], r["line_skipped_count"]) == (2, 1, 1)
    assert len(r["clean_stuck"]) == 1
    lap = r["first_lap_done"]
    assert (lap["t"], lap["lap_s"], lap["lines_done"], lap["lines_total"], lap["skipped"]) == (9, 376.2, 13, 14, ["3"])
    assert (r["shipped_count"], r["last_shipped_t"]) == (2, 90.0)


def test_parse_events_empty():
    r = a.parse_events([], "pode3")
    assert r["first_lap_done"] is None and r["shipped_count"] == 0 and r["last_shipped_t"] is None


STUCK = Path("/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/"
             "55caa273-adb9-4120-9690-692caf9abd99/scratchpad/stuck")
CASES = [
    (STUCK / "tree_d56e6036a", Path("/home/pjw/gz_runs/clean_share_h4_2026-12-13/run1")),
    (STUCK / "tree_7a7a03f93", Path("/home/pjw/gz_runs/r1214/b1/h4/1_on")),
]


def _run(case):
    tree, run = case
    if not (tree / "tools" / "replay.py").exists() or not (run / "fleet_record.jsonl").exists():
        pytest.skip("tree or record not available")
    return a.measure(run, tree)


def test_integration_run1():
    r = _run(CASES[0])
    assert r["replay_same"] and r["first_diff_line"] is None
    inr = [e for e in r["episodes"] if e["in_region"]]
    assert len(inr) == 1
    assert inr[0]["start"] == pytest.approx(264.1, abs=0.15)
    assert inr[0]["end"] == pytest.approx(286.2, abs=0.15)
    assert inr[0]["duration"] == pytest.approx(22.1, abs=0.3)
    assert len(r["clean_stuck"]) == 1


def test_integration_b1():
    r = _run(CASES[1])
    assert r["replay_same"]
    inr = [e for e in r["episodes"] if e["in_region"]]
    assert any(abs(e["start"] - 235.3) < 0.15 and abs(e["end"] - 252.61) < 0.15 for e in inr)
    out = [e for e in r["episodes"] if not e["in_region"] and abs(e["start"] - 305.4) < 0.15]
    assert out and out[0]["x"] == pytest.approx(0.522, abs=0.01) and out[0]["y"] == pytest.approx(0.371, abs=0.01)
