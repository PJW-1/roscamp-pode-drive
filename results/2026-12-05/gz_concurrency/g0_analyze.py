"""Gazebo 동시 2개 시험 분석 (기준: 같은 폴더 CRITERIA.md).

사용: python3 g0_analyze.py <판 폴더>  (그 아래 C0_alone · C1_pairA · C1_pairB/legs/*.json)
- 구간 실시간 비 = (t_end - t_start) / wall_s. 모르면(wall_s 없음 · 0) 기준을 못 채운 것으로 본다.
- 문턱 비교는 반올림 전 값으로 한다(표시만 반올림).
- 구간 기록은 이름까지 맞아야 한다: oe3_to_{e3,oout}_FollowPathMPPI_G_{0,1,2}.json.
"""
import glob, json, math, os, sys

root = sys.argv[1]
CELLS = ("C0_alone", "C1_pairA", "C1_pairB")
CTRL = "FollowPathMPPI_G"
EXPECTED = sorted(f"oe3_to_{g}_{CTRL}_{i}.json" for g in ("e3", "oout") for i in range(3))


def p95(xs):
    xs = sorted(xs)
    if not xs:
        return float("nan")
    k = 0.95 * (len(xs) - 1); f = math.floor(k); c = math.ceil(k)
    return xs[f] + (xs[c] - xs[f]) * (k - f)


def leg_rtf(d):
    w = d.get("wall_s")
    if not w or d.get("t_end") is None or d.get("t_start") is None:
        return None
    return (d["t_end"] - d["t_start"]) / w


res = {}
for cell in CELLS:
    paths = sorted(glob.glob(os.path.join(root, cell, "legs", "*.json")))
    names = [os.path.basename(p) for p in paths]
    rows, comp, rtfs = [], [], []
    for p in paths:
        with open(p, encoding="utf-8") as fh:
            d = json.load(fh)
        r = leg_rtf(d)
        rtfs.append(r)
        rows.append((os.path.basename(p), d.get("status"), None if r is None else round(r, 4),
                     len(d.get("compute", []))))
        comp += [c[2] for c in d.get("compute", []) if c[1] == CTRL]
    known = [r for r in rtfs if r is not None]
    res[cell] = {
        "legs": len(rows), "legs_named_ok": names == EXPECTED, "rows": rows,
        "rtf_unknown": len(rtfs) - len(known),
        "rtf_min": min(known) if known else None,
        "rtf_mean": sum(known) / len(known) if known else None,
        "compute_n": len(comp),
        "compute_p50": sorted(comp)[len(comp) // 2] if comp else None,
        "compute_p95": p95(comp) if comp else None,
        "compute_max": max(comp) if comp else None,
    }


def rtf_ok(c):
    return c["rtf_unknown"] == 0 and c["rtf_min"] is not None and c["rtf_min"] >= 0.95


def p95_ok(c, alone):
    return c["compute_p95"] is not None and alone["compute_p95"] is not None and \
        c["compute_p95"] <= alone["compute_p95"] * 1.10


a, A, B = (res[c] for c in CELLS)
legs_ok = all(res[c]["legs_named_ok"] for c in CELLS)
alone_ok = rtf_ok(a)
c1 = rtf_ok(A) and rtf_ok(B)
c2 = p95_ok(A, a) and p95_ok(B, a)
if not legs_ok:
    verdict = "판정 못 함"
else:
    verdict = "2개 가능" if (alone_ok and c1 and c2) else "2개 불가"
res["verdict"] = {
    "legs_ok": legs_ok, "alone_rtf_ok": alone_ok, "c1_rtf": c1, "c2_p95": c2,
    "p95_ratio_A": A["compute_p95"] / a["compute_p95"] if A["compute_p95"] and a["compute_p95"] else None,
    "p95_ratio_B": B["compute_p95"] / a["compute_p95"] if B["compute_p95"] and a["compute_p95"] else None,
    "verdict": verdict,
}
with open(os.path.join(root, "g0_summary.json"), "w", encoding="utf-8") as fh:
    json.dump(res, fh, ensure_ascii=False, indent=1)
for k, v in res.items():
    if k == "verdict":
        print("VERDICT", v)
        continue
    print(k, {kk: vv for kk, vv in v.items() if kk != "rows"})
    for r in v["rows"]:
        print("   ", r)
