"""헤드리스 80판 판정(CRITERIA.md (c), 판 전 기준 그대로)."""
import json
import statistics as st
import sys

D = sys.argv[1]
runs = {arm: {(r["condition"], r["seed"]): r for r in json.load(open(f"{D}/runs_{arm}.json"))["runs"]}
        for arm in ("main", "fix")}
CONDS = ("default", "no_cleaner", "d2_default", "d2_no_cleaner")
ok = True
for arm in ("main", "fix"):
    rs = runs[arm].values()
    done = sum(r["orders_end"] is not None for r in rs)
    stalls = sum(r["stalled_at"] is not None for r in rs)
    over = sum(r["orders_end"] is None and r["stalled_at"] is None for r in rs)
    fails = sum(sum(r["fails"].values()) for r in rs)
    viol = [(k, r["violations"]) for k, r in runs[arm].items() if r["violations"]]
    spot = sum(sum(r["spot_waited_s"]) for r in rs)
    print(f"{arm}: 판 {len(rs)} 주문끝 {done} 멈춤 {stalls} 900s넘김 {over} 실패사건 {fails} 위반 {viol} spot_waited_s합 {spot}")
    if arm == "fix":
        ok &= len(rs) == 80 and done == 80 and stalls == 0 and over == 0 and fails == 0
        ok &= all(k == ("d2_default", 4) and v == 1 for k, v in viol)
        ok &= spot == 0
same = sum(runs["main"][k]["events_sha1"] == runs["fix"][k]["events_sha1"] for k in runs["main"])
print(f"사건 SHA-1 같은 판: {same}/80")
allm, allf = [], []
for c in CONDS:
    keys = [k for k in runs["main"] if k[0] == c]
    m = [runs["main"][k]["orders_end"] for k in keys]
    f = [runs["fix"][k]["orders_end"] for k in keys]
    if None in m or None in f:
        print(c, "orders_end 없음")
        ok = False
        continue
    allm += m
    allf += f
    diff = st.mean(f) - st.mean(m)
    pct = 100 * diff / st.mean(m)
    lim = pct <= 3.0
    ok &= lim
    print(f"{c}: main {st.mean(m):.1f} s, fix {st.mean(f):.1f} s, 짝 차이 평균 {st.mean([b - a for a, b in zip(m, f)]):+.2f} s ({pct:+.2f} %), 한계 +3 % {'지킴' if lim else '넘음'}")
pct = 100 * (st.mean(allf) - st.mean(allm)) / st.mean(allm)
ok &= pct <= 2.0
print(f"전체: main {st.mean(allm):.1f} s, fix {st.mean(allf):.1f} s ({pct:+.2f} %), 한계 +2 % {'지킴' if pct <= 2.0 else '넘음'}")
print("판정:", "합격" if ok else "불합격")
