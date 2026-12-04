import json, sys, glob, os, math
root = sys.argv[1]
def p95(xs):
    xs = sorted(xs)
    if not xs: return float('nan')
    k = 0.95 * (len(xs) - 1); f = math.floor(k); c = math.ceil(k)
    return xs[f] + (xs[c] - xs[f]) * (k - f)
res = {}
for cell in ("C0_alone", "C1_pairA", "C1_pairB"):
    legs = sorted(glob.glob(os.path.join(root, cell, "legs", "*.json")))
    rows, comp = [], []
    for p in legs:
        d = json.load(open(p))
        rtf = (d["t_end"] - d["t_start"]) / d["wall_s"] if d.get("wall_s") else float('nan')
        rows.append((os.path.basename(p), d["status"], round(rtf, 4), len(d.get("compute", []))))
        comp += [c[2] for c in d.get("compute", []) if c[1] == "FollowPathMPPI_G"]
    res[cell] = {"legs": len(rows), "rows": rows, "rtf_min": min((r[2] for r in rows), default=float('nan')),
                 "rtf_mean": sum(r[2] for r in rows) / len(rows) if rows else float('nan'),
                 "compute_n": len(comp), "compute_p50": p95(comp) if False else sorted(comp)[len(comp)//2] if comp else float('nan'),
                 "compute_p95": p95(comp), "compute_max": max(comp) if comp else float('nan')}
a = res["C0_alone"]; A = res["C1_pairA"]; B = res["C1_pairB"]
ok_legs = all(r["legs"] == 6 for r in res.values())
c1 = A["rtf_min"] >= 0.95 and B["rtf_min"] >= 0.95
c2 = A["compute_p95"] <= a["compute_p95"] * 1.10 and B["compute_p95"] <= a["compute_p95"] * 1.10
alone_ok = a["rtf_min"] >= 0.95
verdict = "판정 못 함" if not ok_legs else ("2개 가능" if (c1 and c2 and alone_ok) else "2개 불가")
res["verdict"] = {"legs_ok": ok_legs, "alone_rtf_ok": alone_ok, "c1_rtf": c1, "c2_p95": c2,
                  "p95_ratio_A": A["compute_p95"] / a["compute_p95"] if a["compute_p95"] else None,
                  "p95_ratio_B": B["compute_p95"] / a["compute_p95"] if a["compute_p95"] else None,
                  "verdict": verdict}
json.dump(res, open(os.path.join(root, "g0_summary.json"), "w"), ensure_ascii=False, indent=1)
for k, v in res.items():
    if k == "verdict": print("VERDICT", v); continue
    print(k, {kk: vv for kk, vv in v.items() if kk != "rows"})
    for r in v["rows"]: print("   ", r)
