"""h4_judge.py 순수 함수 시험(ROS 없이). python3 -m pytest -q test_h4_judge.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import h4_judge  # noqa: E402

PAIRS = {k: {"touch_n": 0, "gap_m": 0.05} for k in h4_judge.TOUCH_PAIRS}


def test_whole_touch_counts_when_every_robot_has_truth():
    t = h4_judge.whole_touch(PAIRS, {"pode1": 9000, "pode2": 9100, "pode3": 9200})
    assert t["touch_n"] == 0 and t["truth_missing"] == []


def test_whole_touch_is_unknown_when_a_robot_has_no_truth():
    t = h4_judge.whole_touch(PAIRS, {"pode1": 0, "pode2": 9100, "pode3": 9200})
    assert t["touch_n"] is None and t["truth_missing"] == ["pode1"]


def test_whole_touch_is_unknown_when_a_robot_has_only_a_short_burst_of_truth():
    # 한 로봇의 참 자세가 짧은 동안만 있으면 판 전체를 본 것이 아니다
    t = h4_judge.whole_touch(PAIRS, {"pode1": 9000, "pode2": 300, "pode3": 9200})
    assert t["touch_n"] is None and t["truth_missing"] == ["pode2"]


def test_whole_touch_is_unknown_when_a_pair_has_no_value():
    t = h4_judge.whole_touch({**PAIRS, "pode1-pode2": {}}, {"pode1": 9000, "pode2": 9100, "pode3": 9200})
    assert t["touch_n"] is None


def test_thin_truth_lists_robots_below_half_of_the_best():
    assert h4_judge.thin_truth({"pode1": 9000, "pode2": 4400, "pode3": 9200}) == ["pode2"]
    assert h4_judge.thin_truth({"pode1": 9000, "pode2": 4700, "pode3": 9200}) == []
    assert h4_judge.thin_truth({}) == ["pode1", "pode2", "pode3"]


# ---- 칸 가드 감시자가 판 중에 멈춘 판은 무효(12-12 사용자 지시 B(2), 창 3 보고 12절 7번) ----
def _guard_run(tmp_path, start="2026-12-12T04:20:00+09:00", exit_at="2026-12-12T04:27:00+09:00"):
    run = tmp_path / "h4" / "1_on"
    run.mkdir(parents=True)
    (run / "fleet_record.jsonl").write_text("{}\n")
    (run / "fleet_check.json").write_text('{"real_time_factor": 1.0}')
    meta = f"[1_on] start {start} full build=/x domain=87 partition=p\n"
    if exit_at:
        meta += f"[1_on] launch exit 0 after 420s {exit_at}\n"
    (run / "run_meta.txt").write_text(meta)
    (tmp_path / "guard").mkdir()
    return run


def _guard_log(tmp_path, *lines):
    (tmp_path / "guard" / "guard.log").write_text("\n".join(lines) + "\n")


def test_a_valid_run_without_guard_stops_has_no_reason(tmp_path):
    run = _guard_run(tmp_path)
    _guard_log(tmp_path, "2026-12-12 04:19:50 pre: ok (WSL 15000 MB, Windows 9000 MB)",
               "2026-12-12 04:27:10 post: clean (WSL 15000 MB, Windows 9000 MB)")
    assert h4_judge.invalid(run) == []


def test_a_guard_stop_inside_the_run_makes_it_invalid(tmp_path):
    run = _guard_run(tmp_path)
    _guard_log(tmp_path, "2026-12-12 04:23:09 watch: low memory during a run (Windows 4400 MB, WSL 9000 MB): stopping this run")
    why = h4_judge.invalid(run)
    assert any("guard" in w and "04:23:09" in w for w in why), why


def test_a_guard_stop_of_another_run_does_not_count(tmp_path):
    run = _guard_run(tmp_path)
    _guard_log(tmp_path, "2026-12-12 04:10:00 watch: low memory during a run (Windows 4400 MB, WSL 9000 MB): stopping this run",
               "2026-12-12 04:40:00 watch: low memory during a run (Windows 4400 MB, WSL 9000 MB): stopping this run")
    assert h4_judge.invalid(run) == []


def test_a_guard_stop_after_start_counts_when_the_run_has_no_exit_line(tmp_path):
    run = _guard_run(tmp_path, exit_at=None)
    _guard_log(tmp_path, "2026-12-12 04:40:00 watch: low memory during a run (Windows 4400 MB, WSL 9000 MB): stopping this run")
    assert any("guard" in w for w in h4_judge.invalid(run))


def test_a_run_folder_one_level_under_the_guard_folder_is_also_seen(tmp_path):
    run = tmp_path / "3_tuck"
    run.mkdir()
    (run / "fleet_record.jsonl").write_text("{}\n")
    (run / "fleet_check.json").write_text('{"real_time_factor": 1.0}')
    (run / "run_meta.txt").write_text("[3_tuck] start 2026-12-11T23:03:00+09:00 full\n")
    (tmp_path / "guard").mkdir()
    _guard_log(tmp_path, "2026-12-11 23:09:01 watch: low memory during a run (Windows 4400 MB, WSL 9000 MB): stopping this run")
    assert any("guard" in w for w in h4_judge.invalid(run))
