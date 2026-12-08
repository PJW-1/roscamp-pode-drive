"""G2 비교: 세 트리(main · team · merged)의 junit xml을 시험 이름으로 맞춰 본다.

사용: python3 compare.py <s1208 폴더>   (예: ~/gg_build/s1208)
출력: 합친 트리에서 실패(failure · error)한 시험과 그 시험의 바탕 상태, 바탕에는 있는데 합친 트리에 없는 시험 수.
시험 이름 = 묶음 이름 + classname + name. 각 트리는 같은 cwd · 대상으로 pytest를 돌려 이름이 맞는다.
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

TREES = ("main", "team", "merged")


def load(out: Path) -> dict:
    res = {}
    for x in sorted(out.glob("*.xml")):
        label = x.stem
        try:
            root = ET.parse(x).getroot()
        except ET.ParseError:
            res[(label, "<xml>", "parse error")] = "error"
            continue
        for tc in root.iter("testcase"):
            key = (label, tc.get("classname", ""), tc.get("name", ""))
            if tc.find("failure") is not None:
                st = "failed"
            elif tc.find("error") is not None:
                st = "error"
            elif tc.find("skipped") is not None:
                st = "skipped"
            else:
                st = "passed"
            res[key] = st
    gx = out / "gtest_xml"
    if gx.is_dir():
        for x in sorted(gx.glob("*.xml")):
            try:
                root = ET.parse(x).getroot()
            except ET.ParseError:
                continue
            for tc in root.iter("testcase"):
                key = ("gtest:" + x.stem, tc.get("classname", ""), tc.get("name", ""))
                bad = tc.find("failure") is not None or tc.find("error") is not None
                res[key] = "failed" if bad else ("skipped" if tc.find("skipped") is not None else "passed")
    return res


def main(base: Path) -> int:
    data = {t: load(base / t / "out") for t in TREES}
    for t in TREES:
        c = {}
        for st in data[t].values():
            c[st] = c.get(st, 0) + 1
        print(f"{t}: {sum(c.values())} tests {c}")
    merged = data["merged"]
    bad = [k for k, st in merged.items() if st in ("failed", "error")]
    print(f"\nmerged failures: {len(bad)}")
    only = 0
    for k in sorted(bad):
        bs = {t: data[t].get(k, "absent") for t in ("main", "team")}
        base_failed = any(v in ("failed", "error") for v in bs.values())
        only += not base_failed
        print(f"  {'BASE-ALSO' if base_failed else 'MERGED-ONLY'}  {'::'.join(k)}  main={bs['main']} team={bs['team']}")
    for t in ("main", "team"):
        gone = [k for k in data[t] if k not in merged]
        print(f"\nin {t} but not in merged: {len(gone)}")
        for k in sorted(gone)[:200]:
            print("  " + "::".join(k))
    print(f"\nMERGED-ONLY failures in the full run: {only}")
    return 0


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1]).expanduser()))
