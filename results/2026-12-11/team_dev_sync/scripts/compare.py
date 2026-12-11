"""G2 판정: 세 트리(main · team · merged)의 전체 판과 다시 돈 판을 시험 이름으로 맞춰 본다.

사용: python3 compare.py <s1211 폴더>   (예: ~/gg_build/s1211)
읽는 것:
  <트리>/out/*.xml, <트리>/out/gtest_xml/*.xml   전체 판 junit (full_tests.sh)
  <트리>/out/summary.txt                          묶음별 종료 코드. xml에 실패가 없는데 종료 코드가 0이 아니면
                                                  (시간 초과 · 기동 실패 · 셸 시험 실패) 그 묶음 전체를 실패 한 번으로 센다
  rerun/<트리>__<묶음>__<n>.xml                   다시 돈 판 (rerun.sh)
  slf_alt/<main|merged>_<n>.xml                   shared_lane_failure 번갈아 판 (slf_alt.sh, 묶음 fleet_manager)
시험 이름 = 묶음 + classname + name.
판정(문서 0.3절): 합친 트리에서 한 번이라도 실패한 시험마다 합친 트리 실패율 k/n과 그 시험이 있는 바탕 트리의
실패율을 견준다. 어느 바탕 트리의 실패율이 합친 트리 실패율 이상이면 BASE-ALSO, 아니면 MERGED-ONLY.
"""
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

TREES = ("main", "team", "merged")
PASS_RC = {"0"}
NEED_RUNS = 4  # 전체 판 1 + 다시 돈 판 3 (문서 0.3 규칙 1 · 3)
SLF = ("fleet_manager", "test.test_scenario_integration",
       "test_scenario_finishes_and_matches_the_contract[shared_lane_failure]")
INCOMPLETE: list = []


def cases(x: Path, label: str):
    try:
        root = ET.parse(x).getroot()
    except ET.ParseError:
        yield (label, "<xml>", "parse error"), "failed"
        return
    for tc in root.iter("testcase"):
        key = (label, tc.get("classname", ""), tc.get("name", ""))
        if tc.find("failure") is not None or tc.find("error") is not None:
            yield key, "failed"
        elif tc.find("skipped") is not None:
            yield key, "skipped"
        else:
            yield key, "passed"


def full_run(out: Path) -> dict:
    res = {}
    for x in sorted(out.glob("*.xml")):
        for key, st in cases(x, x.stem):
            res[key] = st
    gx = out / "gtest_xml"
    for x in sorted(gx.glob("*.xml")) if gx.is_dir() else ():
        for key, st in cases(x, "gtest:" + x.stem):
            res[key] = st
    summ = out / "summary.txt"
    lines = summ.read_text(encoding="utf-8", errors="replace").splitlines() if summ.exists() else []
    if "done" not in lines:
        INCOMPLETE.append(f"{out}: full run not finished (no 'done' in summary.txt)")
    for ln in lines:
        m = re.match(r"^(\S+?)(?:\([^)]*\))? rc=(\d+)", ln)
        if not m or m.group(1) == "build":
            continue
        label, rc = m.group(1), m.group(2)
        if rc in PASS_RC:
            continue
        if label == "gtest":
            if not any(k[0].startswith("gtest:") and v == "failed" for k, v in res.items()):
                res[("gtest", "<run>", "exit code")] = "failed"
            continue
        if not any(k[0] == label and v == "failed" for k, v in res.items()):
            res[(label, "<run>", "exit code")] = "failed"
    return res


def main(base: Path) -> int:
    runs = {t: {} for t in TREES}  # key -> list of statuses
    for t in TREES:
        for key, st in full_run(base / t / "out").items():
            runs[t].setdefault(key, []).append(st)
    for x in sorted((base / "rerun").glob("*.xml")):
        tree, label, _n = x.stem.split("__")
        for key, st in cases(x, label):
            runs[tree].setdefault(key, []).append(st)
    for x in sorted((base / "slf_alt").glob("*.xml")):
        tree = x.stem.rsplit("_", 1)[0]
        for key, st in cases(x, "fleet_manager"):
            runs[tree].setdefault(key, []).append(st)
    for t in TREES:
        c = {}
        for sts in runs[t].values():
            c[sts[0]] = c.get(sts[0], 0) + 1
        print(f"{t}: {len(runs[t])} tests (full run) {c}")

    def rate(sts):
        sts = [s for s in sts if s != "skipped"]
        return (sum(s == "failed" for s in sts), len(sts))

    merged = runs["merged"]
    bad = sorted(k for k, sts in merged.items() if "failed" in sts)
    print(f"\nmerged tests that failed at least once: {len(bad)}")
    only = 0
    for t in ("main", "merged"):
        n = len(runs[t].get(SLF, []))
        if n < NEED_RUNS:
            INCOMPLETE.append(f"shared_lane_failure in {t}: {n} runs < {NEED_RUNS}")
    for k in bad:
        km, nm = rate(merged[k])
        if k[1] != "<run>":
            if nm < NEED_RUNS:
                INCOMPLETE.append(f"{'::'.join(k)}: merged {nm} runs < {NEED_RUNS}")
            for t in ("main", "team"):
                if k in runs[t] and rate(runs[t][k])[1] < NEED_RUNS:
                    INCOMPLETE.append(f"{'::'.join(k)}: {t} {rate(runs[t][k])[1]} runs < {NEED_RUNS}")
        rows, excused = [], False
        for t in ("main", "team"):
            if k in runs[t]:
                kb, nb = rate(runs[t][k])
                rows.append(f"{t} {kb}/{nb}")
                excused |= nb > 0 and kb * nm >= km * nb
            else:
                rows.append(f"{t} absent")
        only += not excused
        print(f"  {'BASE-ALSO' if excused else 'MERGED-ONLY'}  {'::'.join(k)}  merged {km}/{nm}  {'  '.join(rows)}")
    for t in ("main", "team"):
        gone = sorted(k for k in runs[t] if k not in merged and k[1] != "<run>")
        print(f"\nin {t} but not in merged: {len(gone)}")
        for k in gone[:300]:
            print("  " + "::".join(k))
    print(f"\nMERGED-ONLY: {only}")
    for line in INCOMPLETE:
        print("INCOMPLETE  " + line)
    if INCOMPLETE:
        print("G2 CANNOT JUDGE YET (runs missing)" if only == 0 else "G2 FAIL (and runs missing)")
        return 2 if only == 0 else 1
    print("G2", "PASS" if only == 0 else "FAIL")
    return 0 if only == 0 else 1


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1]).expanduser()))
