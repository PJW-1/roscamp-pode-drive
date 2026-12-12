"""make_params.py 시험: clean_share 필드가 없는 FleetParams로 거절을, 있는 것(저장소 또는 더한 사본)으로 만들기를 본다.
저장소에 clean_share가 들어왔든 아니든 같은 시험이 돈다.
python3 -m pytest -q test_make_params.py   (PyYAML만 있으면 된다)"""
from __future__ import annotations

import dataclasses
import sys
import types
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "pc" / "fleet_core"))
import make_params as mp  # noqa: E402
from fleet_core.common import params as real  # noqa: E402

SRC = REPO / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_params.yaml"


def with_clean_share():
    """clean_share 필드가 있는 params 모듈. 저장소에 이미 있으면 그것, 없으면 진짜 params.py를 새 모듈로 읽고
    FleetParams에 clean_share: bool = False를 더한 것(뒤 브랜치 흉내)."""
    if mp.has_field(real):
        return real
    mod = types.ModuleType("params_with_clean_share")
    mod.__file__ = real.__file__
    sys.modules[mod.__name__] = mod  # dataclass가 필드 형 이름을 모듈에서 찾는다
    exec(compile(Path(real.__file__).read_text(encoding="utf-8"), real.__file__, "exec"), mod.__dict__)
    base = mod.FleetParams
    mod.FleetParams = dataclasses.make_dataclass(
        "FleetParams", [("clean_share", "bool", dataclasses.field(default=False))], bases=(base,), frozen=True,
        module=mod.__name__)
    mod.OPTIONAL = mod.OPTIONAL | {"clean_share"}
    return mod


def without_clean_share():
    """clean_share 필드가 없는 FleetParams를 가진 모듈(옛 설치본 흉내)."""
    @dataclasses.dataclass(frozen=True)
    class FleetParams:
        clean_max_laps: int = 0
    return types.SimpleNamespace(FleetParams=FleetParams, __file__="old/params.py")


def src_without_clean_share(tmp_path):
    """저장소 원본에서 `clean_share:` 줄을 뺀 사본(키 없는 옛 파일)."""
    src = tmp_path / "src_old.yaml"
    lines = SRC.read_text(encoding="utf-8").splitlines(keepends=True)
    src.write_text("".join(x for x in lines if not x.startswith("clean_share:")), encoding="utf-8")
    return src


def test_refuses_when_the_install_has_no_clean_share_field(tmp_path):
    dst = tmp_path / "p.yaml"
    with pytest.raises(LookupError):
        mp.make(without_clean_share(), SRC, dst)
    assert not dst.exists()


def test_appends_clean_share_and_sets_one_lap(tmp_path):
    dst = tmp_path / "p.yaml"
    src = src_without_clean_share(tmp_path)
    diff = mp.make(with_clean_share(), src, dst)
    assert diff == {"clean_share": (False, True), "clean_max_laps": (0, 1)}
    text = dst.read_text(encoding="utf-8")
    assert text.endswith("clean_share: true\n") and text.count("\nclean_share:") == 1
    src_lines = src.read_text(encoding="utf-8").splitlines()
    out_lines = text.splitlines()
    changed = [(a, b) for a, b in zip(src_lines, out_lines, strict=False) if a != b]
    assert len(out_lines) == len(src_lines) + 1 and len(changed) == 1 and changed[0][1].startswith("clean_max_laps: 1 ")


def test_sets_an_existing_clean_share_line_in_place(tmp_path):
    src = tmp_path / "src.yaml"
    src.write_text(src_without_clean_share(tmp_path).read_text(encoding="utf-8")
                   + "clean_share: false   # 뒤 브랜치 기본\n", encoding="utf-8")
    dst = tmp_path / "p.yaml"
    diff = mp.make(with_clean_share(), src, dst)
    assert diff == {"clean_share": (False, True), "clean_max_laps": (0, 1)}
    assert dst.read_text(encoding="utf-8").endswith("clean_share: true   # 뒤 브랜치 기본\n")


def test_the_branch_file_with_clean_share_false_becomes_true(tmp_path):
    if "\nclean_share: false" not in SRC.read_text(encoding="utf-8"):
        pytest.skip("this tree has no clean_share line")
    dst = tmp_path / "p.yaml"
    diff = mp.make(with_clean_share(), SRC, dst)
    assert diff == {"clean_share": (False, True), "clean_max_laps": (0, 1)}
    text = dst.read_text(encoding="utf-8")
    assert "\nclean_share: true" in text and "\nclean_share: false" not in text
    assert text.count("\nclean_share_width_m: 0.45") == 1


def test_render_refuses_a_source_without_clean_max_laps_zero():
    with pytest.raises(ValueError):
        mp.render("clean_max_laps: 2\n", 1)
