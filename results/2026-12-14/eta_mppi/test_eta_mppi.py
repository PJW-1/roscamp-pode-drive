# 판정 줄 순서(criteria.md 3절): 판 수 → 깨끗한 조각 수 → 회전 조각
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import eta_mppi as M  # noqa: E402


def test_fewer_than_three_runs_keeps_the_undetermined_line():
    base = "UNDETERMINED: only 2 usable run(s), the criteria need 3 or more"
    assert M.verdict_line(base, 2, 10, 5) == base


def test_fewer_than_thirty_clean_legs_is_unmeasured():
    assert M.verdict_line("KEEP 1.0 / 1.0 / 0.05: x", 3, 29, 9).startswith("UNMEASURED: clean nav_goal legs 29 < 30")


def test_thirty_clean_legs_is_judged():
    assert M.verdict_line("KEEP 1.0 / 1.0 / 0.05: x", 3, 30, 5) == "KEEP 1.0 / 1.0 / 0.05: x"


def test_too_few_turn_legs_is_noted():
    line = M.verdict_line("CHANGE to 0.9 / 1.0 / 0.05: y", 3, 40, 4)
    assert line.startswith("CHANGE to 0.9 / 1.0 / 0.05: y") and "nav_turn_rps not measured" in line


def test_parse_run_splits_at_the_last_at():
    name, rec, code = M.parse_run("s3=/a/b@c/rec.jsonl@/src/x")
    assert (name, str(rec), str(code)) == ("s3", "/a/b@c/rec.jsonl", "/src/x")


def test_too_few_turn_legs_is_noted_even_when_unmeasured():
    line = M.verdict_line("KEEP 1.0 / 1.0 / 0.05: x", 3, 19, 4)
    assert line.startswith("UNMEASURED") and "nav_turn_rps not measured" in line


def test_too_few_turn_legs_is_noted_even_with_too_few_runs():
    line = M.verdict_line("UNDETERMINED: only 2 usable run(s), the criteria need 3 or more", 2, 10, 0)
    assert line.startswith("UNDETERMINED") and "nav_turn_rps not measured" in line


def test_no_usable_run_still_gives_a_verdict_line():
    line = M.no_run_line({"s3": "replay differs"})
    assert line.startswith("**판정: UNDETERMINED: only 0 usable run(s)") and "s3: replay differs" in line


def test_a_gzipped_record_is_read_as_the_plain_one(tmp_path):
    import gzip
    text = '{"params": {"nav_speed_mps": 0.12}}\n{"t": 1.0}\n'
    gz = tmp_path / "fleet_record.jsonl.gz"
    gz.write_bytes(gzip.compress(text.encode("utf-8")))
    out = M.plain_record(gz, tmp_path / "work", "s9")
    assert out.suffix == ".jsonl" and out.read_text(encoding="utf-8") == text


def test_a_plain_record_is_used_where_it_is(tmp_path):
    rec = tmp_path / "fleet_x.jsonl"
    rec.write_text("{}\n", encoding="utf-8")
    assert M.plain_record(rec, tmp_path / "work", "s9") == rec


def test_a_name_given_twice_is_refused():
    import pytest
    runs = [("s3", None, None), ("s3", None, None)]
    with pytest.raises(SystemExit, match="s3"):
        M.check_names(runs, [])


def test_a_reference_run_cannot_share_a_name_with_a_run():
    import pytest
    with pytest.raises(SystemExit, match="s5"):
        M.check_names([("s5", None, None)], [("s5", None, None)])


def test_distinct_names_pass():
    M.check_names([("a", None, None), ("b", None, None)], [("c", None, None)])


def test_two_names_for_one_path_get_two_files(tmp_path):
    import gzip
    a, b = tmp_path / "a.jsonl.gz", tmp_path / "b.jsonl.gz"
    a.write_bytes(gzip.compress(b"A\n"))
    b.write_bytes(gzip.compress(b"B\n"))
    pa = M.plain_record(a, tmp_path / "work", "b")
    pb = M.plain_record(b, tmp_path / "work", "./b")
    assert pa != pb and pa.read_text() == "A\n" and pb.read_text() == "B\n"
