#!/usr/bin/env python3
"""MPPI G 칸 장면 판정(2026-12-09): g 칸 대 rpp 칸.

    python3 judge.py --scene fleet8 <g_metrics.py --json 출력 jsonl>... [--md out.md]

출처: a1207/g9b(681b6a04) results/2026-12-06/cleaner_yield_gz/scripts/g9b_judge.py의 입력 꼴과 "모르면 판정 못 함"을 따랐다.
입력은 판마다 {"facts": ..., "discard": [...]} 한 줄. 버린 판(discard가 비지 않음)은 세지 않는다.
- J1 접촉: g 칸 유효 판의 접촉 합이 0. None인 판이 있으면 판정 못 함.
- J2 몸 틈: g 칸 최소 몸 틈 최솟값 ≥ rpp 칸 최소 몸 틈 최솟값(여유값 없음). None인 판이 있으면 판정 못 함.
- J3 출고: g 칸 판당 출고 평균 ≥ rpp 칸 판당 출고 평균.
- J4 10 s 멈춤: g 칸 10 s 멈춤 합이 0. None인 판이 있으면 판정 못 함.
- 판 수: 칸마다 유효 NEED판. 모자라면 판정 못 함. 단 g 칸 유효 판에 접촉이 있으면(조기 종료) 판 수와 무관하게 불합격.
- 장면 판정(이 파일에서 정한 앞뒤): g 칸 접촉 → 불합격, 판 수 부족 → 판정 못 함, 두 칸의 빌드(run_meta build · code)가
  섞임 → 판정 못 함, G 설정이 칸과 맞지 않는 판(기준 3절) → 판정 못 함, 걸린 항목 하나라도 → 불합격, 판정 못 한 항목이 있으면 → 판정 못 함, 넷 모두 통과 → 합격.
끝 코드: 0 합격, 1 불합격, 2 판정 못 함.
"""
import argparse
import json
import statistics as st
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from g_metrics import g_setup_ok  # noqa: E402

NEED = 5
PASS, FAIL, UNKNOWN = "통과", "불합격", "판정 못 함"


def load_rows(paths, scene):
    """(유효 판들, 버렸지만 접촉이 있는 g 칸 판들). 같은 판 이름이 두 번 나오면 내용이 같을 때만 하나로 치고, 다르면 멈춘다."""
    rows, extra = {}, {}
    for p in paths:
        for line in Path(p).read_text(encoding="utf-8").splitlines():
            if line.strip():
                r = json.loads(line)
                f = r["facts"]
                if f["scene"] != scene:
                    continue
                into = rows if not r["discard"] else extra
                if r["discard"] and not (f["cell"] == "g" and f.get("contacts")):
                    continue
                run = f["run"]
                if run in into and into[run] != f:
                    sys.exit(f"run {run} appears twice with different facts")
                into[run] = f
    return list(rows.values()), list(extra.values())


def vals(runs, key):
    v = [r.get(key) for r in runs]
    return None if any(x is None for x in v) else v


def judge(scene, rows, out, discarded_contacts=()):
    """장면 판정과 항목별 결과. out에 사람이 읽을 줄을 더한다.
    discarded_contacts: 버렸지만 접촉이 있는 g 칸 판(기준 5절, 버려도 접촉은 불합격 근거)."""
    g = [r for r in rows if r["cell"] == "g"]
    rpp = [r for r in rows if r["cell"] == "rpp"]
    out.append(f"### {scene}: g 칸 유효 {len(g)}판 {[r['run'] for r in g]}, rpp 칸 유효 {len(rpp)}판 "
               f"{[r['run'] for r in rpp]}")
    items = {}
    gc = [r["contacts"] for r in g]
    # 불합격 근거는 G가 실제로 돈 판에서만 센다(설정이 어긋난 판은 아래에서 판정 못 함)
    ran = [r for r in g if g_setup_ok(r)]
    touched = [r["run"] for r in ran if r["contacts"]] + [r["run"] for r in discarded_contacts if g_setup_ok(r)]
    if touched:
        out.append(f"J1 접촉: g 칸 접촉 판 {touched} -> 불합격(조기 종료, 판 수와 무관, 버린 판 포함)")
        items["J1"] = FAIL
        return FAIL, items
    stalled = [r["run"] for r in ran if r.get("stalls_10s")]
    if stalled:
        out.append(f"J4 10 s 멈춤: g 칸 멈춤 판 {stalled} -> 불합격(판 수와 무관)")
        items["J4"] = FAIL
        return FAIL, items
    if len(g) < NEED or len(rpp) < NEED:
        out.append(f"판 수 부족(칸마다 유효 {NEED}판) -> 판정 못 함")
        return UNKNOWN, items
    builds = {(r.get("build"), r.get("code")) for r in rows if r.get("build") or r.get("code")}
    if len(builds) > 1:
        out.append(f"빌드가 섞임 {sorted(map(str, builds))} -> 판정 못 함")
        return UNKNOWN, items
    # 기준 3절: g 칸은 G가 실제로 돌았고 rpp 칸에는 G가 없어야 한다
    bad = [r["run"] for r in rows if not g_setup_ok(r)]
    if bad:
        out.append(f"G 설정이 칸과 맞지 않는 판 {bad} -> 판정 못 함")
        return UNKNOWN, items
    # J1
    if any(c is None for c in gc):
        items["J1"] = UNKNOWN
        out.append(f"J1 접촉: 모르는 판 {[r['run'] for r in g if r['contacts'] is None]} -> 판정 못 함")
    else:
        items["J1"] = PASS
        out.append(f"J1 접촉 합: g {sum(gc)} (rpp {[r['contacts'] for r in rpp]}) -> 통과")
    # J2
    a, b = vals(g, "min_body_gap"), vals(rpp, "min_body_gap")
    if a is None or b is None:
        items["J2"] = UNKNOWN
        out.append("J2 몸 틈: 값 없는 판이 있음 -> 판정 못 함")
    else:
        items["J2"] = PASS if min(a) >= min(b) else FAIL
        out.append(f"J2 최소 몸 틈: g {min(a) * 1000:.1f} mm, rpp {min(b) * 1000:.1f} mm -> {items['J2']}")
    # J3
    sa, sb = st.fmean(r["shipped"] for r in g), st.fmean(r["shipped"] for r in rpp)
    items["J3"] = PASS if sa >= sb else FAIL
    out.append(f"J3 출고 평균: g {sa:.2f}, rpp {sb:.2f} -> {items['J3']}")
    # J4
    s = vals(g, "stalls_10s")
    if s is None:
        items["J4"] = UNKNOWN
        out.append("J4 10 s 멈춤: 값 없는 판이 있음 -> 판정 못 함")
    else:
        items["J4"] = PASS if sum(s) == 0 else FAIL
        sr = vals(rpp, "stalls_10s")
        out.append(f"J4 10 s 멈춤 합: g {sum(s)} (rpp {'-' if sr is None else sum(sr)}) -> {items['J4']}")
    if FAIL in items.values():
        return FAIL, items
    if UNKNOWN in items.values():
        return UNKNOWN, items
    return "합격", items


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("jsonl", nargs="+")
    ap.add_argument("--md", type=Path)
    a = ap.parse_args()
    out = []
    rows, extra = load_rows(a.jsonl, a.scene)
    verdict, items = judge(a.scene, rows, out, extra)
    table = ["", "| 장면 | J1 접촉 | J2 몸 틈 | J3 출고 | J4 10 s 멈춤 | 판정 |", "|---|---|---|---|---|---|",
             f"| {a.scene} | " + " | ".join(items.get(k, "-") for k in ("J1", "J2", "J3", "J4")) + f" | {verdict} |"]
    text = "\n".join(out + table) + "\n"
    print(text, end="")
    if a.md:
        a.md.write_text(text, encoding="utf-8")
    sys.exit({"합격": 0, FAIL: 1}.get(verdict, 2))


if __name__ == "__main__":
    main()
