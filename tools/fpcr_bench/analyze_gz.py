"""Gazebo 판 판정(기준 4절 + 2.5 판정 순서). OUT/V0/trials.jsonl, OUT/V2/trials.jsonl을 읽는다.

    python3 tools/fpcr_bench/analyze_gz.py OUT

실시간 비 0.9 밑인 판은 버리고 수를 적는다. 나머지는 analyze.classify로 가른다(정의 2.4).
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from analyze import classify, pct  # noqa: E402

RTF_MIN = 0.9


def load(path: Path) -> list:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line]


def tally(recs: list) -> dict:
    low = [r for r in recs if r.get("rtf") is not None and r["rtf"] < RTF_MIN]
    kept = [r for r in recs if r not in low]
    cl = [classify(r) for r in kept]
    m = [c for c in cl if not c["unmeasured"]]
    lost = [c for c in m if c["h2"] or c["unaccepted"]]
    rec_s = [c["rec_s"] for c in m if c["rec_s"] is not None]
    rtfs = [r["rtf"] for r in recs if r.get("rtf") is not None]
    return {
        "trials": len(recs), "low_rtf_dropped": len(low), "kept": len(kept),
        "measured": len(m), "unmeasured": len(cl) - len(m),
        "unmeasured_reasons": sorted({c["unmeasured"] for c in cl if c["unmeasured"]}),
        "h1": sum(c["h1"] for c in m), "h1_after_h2": sum(c["h1_after_h2"] for c in m),
        "h2": sum(c["h2"] for c in m), "unaccepted": sum(c["unaccepted"] for c in m),
        "lost_recovered": sum(c["recovered"] for c in lost), "lost": len(lost),
        "rec_median_s": pct(rec_s, 0.5), "rec_p95_s": pct(rec_s, 0.95),
        "rtf_min": min(rtfs) if rtfs else None, "rtf_median": pct(rtfs, 0.5),
    }


def verdict(v0: dict, v2: dict) -> dict:
    """항목마다 통과 · 불합격 · 판정 못 함(2.5 순서: V2 못 잰 판 → V0 재현 → V2 기준)."""
    out = {}
    if not v0["trials"] or not v2["trials"]:
        return {"H1": "미실행", "H2": "미실행"}
    for item, seen, ok in (("H1", v0["h1"], v2["h1"] == 0),
                           ("H2", v0["h2"], v2["lost_recovered"] == v2["lost"])):
        if v2["unmeasured"]:
            out[item] = "불합격(V2 못 잰 판)"
        elif seen == 0:
            out[item] = "판정 못 함(V0 재현 없음)"
        else:
            out[item] = "통과" if ok else "불합격"
    return out


def main():
    out = Path(sys.argv[1])
    v0, v2 = (tally(load(out / v / "trials.jsonl")) for v in ("V0", "V2"))
    res = {"V0": v0, "V2": v2, "verdict": verdict(v0, v2)}
    (out / "summary_gz.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
    print(json.dumps(res, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
