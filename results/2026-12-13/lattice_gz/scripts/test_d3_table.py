"""d3_table.py: D3 보기 판은 칸당 2판이고 보충 판(_r1)이 없다. 보충 폴더가 있으면 섞지 않고 거절한다."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import d3_table  # noqa: E402


def test_refuses_a_top_up_folder(tmp_path):
    (tmp_path / "tb_pre__lattice").mkdir()
    (tmp_path / "tb_pre__lattice_r1").mkdir()
    with pytest.raises(SystemExit) as e:
        d3_table.main(["--root", str(tmp_path)])
    assert e.value.code == 2


def test_reads_two_runs_per_cell_and_restores_judge(tmp_path, monkeypatch):
    seen = []

    def fake_cell_rows(root, scene, setting, scene_dir):
        seen.append(d3_table.judge.REPS)
        return [], {"state": "done"}

    monkeypatch.setattr(d3_table.judge, "cell_rows", fake_cell_rows)
    before = d3_table.judge.REPS
    assert d3_table.main(["--root", str(tmp_path)]) == 0
    assert seen == [2, 2]  # 두 칸 모두 2판 기준으로 읽는다
    assert d3_table.judge.REPS == before == 5  # 12-12 판정기 값은 그대로 남는다


def test_restores_judge_reps_when_reading_fails(tmp_path, monkeypatch):
    def broken_cell_rows(root, scene, setting, scene_dir):
        raise RuntimeError("bag read failed")

    monkeypatch.setattr(d3_table.judge, "cell_rows", broken_cell_rows)
    before = d3_table.judge.REPS
    with pytest.raises(RuntimeError):
        d3_table.main(["--root", str(tmp_path)])
    assert d3_table.judge.REPS == before == 5
