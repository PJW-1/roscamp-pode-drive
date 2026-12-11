#!/usr/bin/env python3
"""release/demo-1214 회귀 종합 판정(README 0절).

  rel_judge.py r3 <scen 폴더> <src> [--json f]   R3 팀 시나리오: real_* 뺀 시나리오 전부가 첫 판 'scenario PASS'
  rel_judge.py r4 <g5 폴더> [--json f]           R4 수동 출고 세 경우: <경우>-1/check.json의 pass가 모두 참
  rel_judge.py headless <B(~/gg_build/r1214)>     R0 ~ R4 -> B/headless_verdict.json
  rel_judge.py final <B> <R(Gazebo 판 뿌리)> [--out <폴더>]
      headless_verdict.json + R/rel_gz_verdict.json -> release_verdict.json, release_verdict.md(보고서용 한글 표)
      B/rel_commit.txt(헤드리스)와 R/rel_commit.txt(Gazebo)의 커밋이 다르거나 없으면 판정 불가
끝 코드: 0 합격, 4 불합격, 3 판정 불가(간헐 · 판정 불가 · 돌지 않음은 합격이 아니다)
판정 값: PASS 합격, FAIL 불합격, INTERMITTENT 간헐(합격 아님), UNDETERMINED 판정 불가.
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

CASES = ("take_full", "lock", "put_empty")
KO = {"PASS": "합격", "FAIL": "불합격", "INTERMITTENT": "간헐(합격 아님)", "UNDETERMINED": "판정 불가"}
RANK = {"FAIL": 3, "UNDETERMINED": 2, "INTERMITTENT": 1, "PASS": 0}
NAMES = {"R0": "프로필", "R1": "빌드", "R2": "전체 시험", "R3": "팀 시나리오(G3)", "R4": "수동 출고(G5)",
         "R5": "Gazebo 운반 왕복", "R6": "Gazebo H4", "R7": "Gazebo 청소 칸"}


def load(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def text(p: Path) -> str:
    return p.read_text(encoding="utf-8", errors="replace") if p.is_file() else ""


def r3(scen: Path, src: Path) -> dict:
    want = sorted(p.stem for p in (src / "sim" / "fake_robots" / "scenarios").glob("*.yaml") if not p.stem.startswith("real_"))
    rows, failed = {}, []
    for sc in want:
        v = text(scen / "runs" / sc / "verdict.txt").strip()
        ok = re.match(rf"^{re.escape(sc)}: scenario PASS\b", v) is not None
        rows[sc] = v or "NO VERDICT FILE"
        if not ok:
            failed.append(sc)
    verdict = "UNDETERMINED" if not want else "PASS" if not failed else "FAIL"
    return {"item": "R3", "verdict": verdict, "scenarios": len(want), "failed": failed, "lines": rows}


def r4(g5: Path) -> dict:
    res, verdict = {}, "PASS"
    for c in CASES:
        j = load(g5 / f"{c}-1" / "check.json")
        if not isinstance(j, dict) or "pass" not in j:
            res[c] = {"pass": None, "why": "check.json missing or without pass"}
            verdict = "FAIL" if verdict == "FAIL" else "UNDETERMINED"
            continue
        res[c] = {"pass": j["pass"], "failed_checks": [k for k, v in (j.get("checks") or {}).items() if not v.get("ok")]}
        if j["pass"] is not True:
            verdict = "FAIL"
    return {"item": "R4", "verdict": verdict, "cases": res}


def r0(d: Path) -> dict:
    lines = text(d / "r0_summary.txt").splitlines()
    pc = load(d / "params_check.json")
    tests = {t: next((ln for ln in lines if ln.startswith(t + " ")), None) for t in ("test_robots", "test_fleet")}
    items = {t: (None if ln is None else ln.split()[1] == "PASS") for t, ln in tests.items()}
    items["params"] = None if not isinstance(pc, dict) else pc.get("verdict") == "PASS"
    vals = list(items.values())
    verdict = "FAIL" if False in vals else "PASS" if all(v is True for v in vals) else "UNDETERMINED"
    return {"item": "R0", "verdict": verdict, "items": items, "lines": lines,
            "params_diff": pc.get("diff") if isinstance(pc, dict) else None}


def r1(out: Path) -> dict:
    first = text(out / "summary.txt").splitlines()[:1]
    line = first[0] if first else ""
    m = re.match(r"^build rc=(\d+) packages=(\d+) failed_pkgs=(\d+)", line)
    if not m:
        return {"item": "R1", "verdict": "UNDETERMINED", "line": line}
    ok = m.group(1) == "0" and m.group(3) == "0"
    return {"item": "R1", "verdict": "PASS" if ok else "FAIL", "line": line}


def headless(b: Path) -> dict:
    items = {"R0": r0(b / "r0"), "R1": r1(b / "release" / "out")}
    for k, f in (("R2", "r2.json"), ("R3", "r3.json"), ("R4", "r4.json")):
        j = load(b / f)
        items[k] = j if isinstance(j, dict) and j.get("verdict") in RANK else {"item": k, "verdict": "UNDETERMINED",
                                                                                "why": f"{f} missing (not run?)"}
    worst = max((x["verdict"] for x in items.values()), key=RANK.get)
    res = {"verdict": worst, "items": items, "commit": text(b / "rel_commit.txt").strip() or None}
    (b / "headless_verdict.json").write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding="utf-8")
    return res


def note_of(k: str, x: dict) -> str:
    if k == "R0":
        return f"{x.get('items')} diff {x.get('params_diff')}"
    if k == "R1":
        return x.get("line", "")
    if k == "R2":
        return (f"{x.get('counts')}, 알려진 실패 {len(x.get('known_failures') or [])}, 환경 {len(x.get('env_failures') or [])}, "
                f"다시 돈 것 {[(r['test'], r['rerun']) for r in x.get('reruns') or []]}")
    if k == "R3":
        return f"시나리오 {x.get('scenarios')}개, 첫 판 실패 {x.get('failed')}"
    if k == "R4":
        return ", ".join(f"{c} {v.get('pass')}" for c, v in (x.get("cases") or {}).items())
    runs = x.get("run_results") or []
    parts = [f"판 {i + 1}: 까닭 {r.get('reasons')}" + (f", 판정 불가 {r['undetermined']}" if r.get("undetermined") else "")
             + f", 기록 {json.dumps(r.get('record'), ensure_ascii=False)[:300]}" for i, r in enumerate(runs)]
    return "; ".join(parts) or x.get("note", "")


def final(b: Path, r: Path, out: Path) -> dict:
    h = load(b / "headless_verdict.json")
    g = load(r / "rel_gz_verdict.json")
    items = dict((h or {}).get("items") or {})
    for k in ("R0", "R1", "R2", "R3", "R4"):
        items.setdefault(k, {"verdict": "UNDETERMINED", "why": "headless_verdict.json missing"})
    for k, gk in (("R5", "r5"), ("R6", "r6"), ("R7", "r7")):
        s = ((g or {}).get("items") or {}).get(gk)
        items[k] = {**s, "verdict": s["decision"]} if isinstance(s, dict) and s.get("decision") in RANK else \
            {"verdict": "UNDETERMINED", "why": "rel_gz_verdict.json missing or scene not run"}
    # 헤드리스와 Gazebo가 같은 release 커밋에서 돈 것이어야 R0 ~ R7을 한 트리의 판정으로 합친다
    hc, gc = (h or {}).get("commit"), text(r / "rel_commit.txt").strip() or None
    same = hc is not None and hc == gc
    worst = max((x["verdict"] for x in items.values()), key=RANK.get)
    if not same:
        worst = max(worst, "UNDETERMINED", key=RANK.get)
    res = {"verdict": worst, "items": items, "commit": {"headless": hc, "gazebo": gc, "same": same}}
    rows = [f"커밋: 헤드리스 `{hc}`, Gazebo `{gc}`{'' if same else ' (다르거나 없음: 합격으로 셀 수 없음)'}", "",
            "| 항목 | 내용 | 판정 | 근거 |", "|---|---|---|---|"]
    for k in sorted(items):
        x = items[k]
        rows.append(f"| {k} | {NAMES[k]} | {KO[x['verdict']]} | {note_of(k, x).replace('|', '/')} |")
    head = {"PASS": "합격", "FAIL": "불합격", "INTERMITTENT": "합격 아님(간헐)", "UNDETERMINED": "합격 아님(판정 불가)"}[worst]
    rows.append(f"\n**release 회귀: {head}** "
                "(R0 ~ R7 모두 합격일 때만 합격. 시간 항목과 launch 끝 코드는 판정하지 않음)")
    out.mkdir(parents=True, exist_ok=True)
    (out / "release_verdict.json").write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding="utf-8")
    (out / "release_verdict.md").write_text("\n".join(rows) + "\n", encoding="utf-8")
    print("\n".join(rows))
    return res


def code(v: str) -> int:
    return {"PASS": 0, "FAIL": 4}.get(v, 3)


def main(argv: list[str]) -> int:
    def dump(r):
        if "--json" in argv:
            Path(argv[argv.index("--json") + 1]).write_text(json.dumps(r, indent=1, ensure_ascii=False), encoding="utf-8")
        print(json.dumps(r, ensure_ascii=False))
        return code(r["verdict"])
    if argv[0] == "r3":
        return dump(r3(Path(argv[1]), Path(argv[2])))
    if argv[0] == "r4":
        return dump(r4(Path(argv[1])))
    if argv[0] == "headless":
        h = headless(Path(argv[1]))
        print(json.dumps({"verdict": h["verdict"], **{k: v["verdict"] for k, v in h["items"].items()}}))
        return code(h["verdict"])
    if argv[0] == "final":
        out = Path(argv[argv.index("--out") + 1]) if "--out" in argv else Path(argv[2])
        return code(final(Path(argv[1]), Path(argv[2]), out)["verdict"])
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
