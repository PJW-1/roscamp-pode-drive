"""N1 · N2 집계: tally.py <runs.csv>"""
import csv, math, sys
from collections import defaultdict
d = defaultdict(lambda: {"n": 0, "runs": 0, "vic": 0, "dead": 0, "rem": 0, "first": []})
for r in csv.DictReader(open(sys.argv[1])):
    x = d[r["cond"]]; x["n"] += 1; x["runs"] += int(r["hung"]) > 0; x["vic"] += int(r["hung"]); x["dead"] += int(r["dead"]); x["rem"] += int(r["removed"])
    if r["first_s"]: x["first"].append(float(r["first_s"]))
def fisher(a, n1, c, n2):
    k = a + c; p = lambda x: math.comb(n1, x) * math.comb(n2, k - x) / math.comb(n1 + n2, k)
    return sum(p(x) for x in range(max(0, k - n2), min(n1, k) + 1) if p(x) <= p(a) * (1 + 1e-9))
for c in ("S0", "S1", "B0"):
    x = d[c]; f = sorted(x["first"])
    print(f"{c}: 멈춘 판 {x['runs']}/{x['n']}, 멈춘 victim {x['vic']}/{x['n']*5}, 비정상 종료 {x['dead']}, 없앤 토픽 {x['rem']/x['n']:.0f}/판, 첫 멈춤 중앙값 {f[len(f)//2] if f else '-'} s")
a, b, s = d["S0"], d["B0"], d["S1"]
print(f"고치기 전과 뒤(판): p = {fisher(a['runs'], a['n'], s['runs'], s['n']):.1e}")
print(f"서버와 기본 방식: 판 p = {fisher(a['runs'], a['n'], b['runs'], b['n']):.2f}, victim p = {fisher(a['vic'], a['n']*5, b['vic'], b['n']*5):.2f}")
