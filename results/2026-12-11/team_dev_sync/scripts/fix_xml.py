"""다시 돈 판 한 번의 결과를 xml에 맞춘다(rerun.sh · slf_alt.sh가 부른다).

사용: python3 fix_xml.py <xml> <pytest 대상> <종료 코드>
xml이 없거나 깨졌거나, 종료 코드가 0 · 1이 아닌데(시간 초과 · 기동 실패 · 사용 오류) xml에 실패가 없으면
그 대상 이름으로 실패 하나를 적은 xml을 새로 쓴다. 이름은 pytest junit과 같게 만든다:
test/test_x.py::C::f[p] -> classname test.test_x.C, name f[p].
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from xml.sax.saxutils import quoteattr


def names(target: str):
    path, *rest = target.split("::")
    mod = path[:-3] if path.endswith(".py") else path
    mod = mod.replace("/", ".")
    return ".".join([mod] + rest[:-1]), rest[-1] if rest else mod


def main(xml: Path, target: str, rc: int) -> None:
    failed = False
    try:
        root = ET.parse(xml).getroot()
        cases = list(root.iter("testcase"))
        failed = any(tc.find("failure") is not None or tc.find("error") is not None for tc in cases)
        ok = bool(cases)
    except (ET.ParseError, FileNotFoundError):
        ok = False
    if ok and (rc in (0, 1) or failed):
        return
    cls, name = names(target)
    xml.write_text(f'<testsuites><testsuite name="rerun"><testcase classname={quoteattr(cls)} '
                   f'name={quoteattr(name)}><failure message={quoteattr(f"run rc={rc}, no usable xml")}/>'
                   f'</testcase></testsuite></testsuites>', encoding="utf-8")


if __name__ == "__main__":
    main(Path(sys.argv[1]), sys.argv[2], int(sys.argv[3]))
