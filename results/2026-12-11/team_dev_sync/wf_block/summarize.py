"""out/*.jsonl -> 마크다운 표 두 개(장면 요약, 씨드별)."""
import json
import statistics as st
import sys
from collections import defaultdict

rows = []
for p in sys.argv[1:]:
    rows += [json.loads(line) for line in open(p, encoding="utf-8")]


def scene(r):
    return f"x={r['pos'][0]:.2f} {r['t0']:.0f}~{r['t0'] + r['dur']:.0f}s"


g = defaultdict(list)
for r in rows:
    g[(scene(r), r["tree"])].append(r)

print("| 장면(사람 x, y=0.195, 시간) | 트리 | 판 | W_F 몫 닫힘 s 평균(최대) | 그 닫힘이 있던 판 | 창 안 W_F 점유 s 평균 | "
      "전체 닫힘 s 평균 | 떠난 뒤 열림 s 최대 | BLOCKED 로봇 재출발 s 최대 | DEADLOCK_SEEN | 모두 멈춤 최대 s | "
      "주문 완료 | 완료 시각 s 평균(최대) | BLOCKED_WAIT 합 | I5 도크 오판 | 다른 위반 |")
print("|" + "---|" * 16)
for k in sorted(g, key=lambda k: (k[0], k[1] != "merged")):
    rs = g[k]
    wf = [r["dock_only_closed_wf_s"] for r in rs]
    fin = [r["finished_t"] for r in rs if r["finished_t"] is not None]
    oa = [r["open_after_s"] for r in rs if r["open_after_s"] is not None]
    res = [v for r in rs for v in r["resume_after_t1"].values()]
    other = defaultdict(int)
    for r in rs:
        for c, n in r["viol"].items():
            other[c] += n
    miss = "" if len(oa) == len(rs) else f" (열림 못 봄 {len(rs) - len(oa)})"
    print(f"| {k[0]} | {k[1]} | {len(rs)} | {st.mean(wf):.1f} ({max(wf):.1f}) | {sum(1 for x in wf if x > 0)} | "
          f"{st.mean(r['wf_occupied_in_window_s'] for r in rs):.1f} | {st.mean(r['closed_s'] for r in rs):.1f} | "
          f"{max(oa) if oa else '-'}{miss} | "
          f"{max(res) if res else '-'} | {sum(r['deadlock'] for r in rs)} | "
          f"{max(r['max_all_still_s'] for r in rs):.1f} | {sum(r['finished'] == r['total'] for r in rs)}/{len(rs)} | "
          f"{st.mean(fin):.1f} ({max(fin):.1f}) | {sum(r['codes'].get('BLOCKED_WAIT', 0) for r in rs)} | "
          f"{sum(r['i5_dock'] for r in rs)} | {dict(other) or '-'} |")

print()
print("| 장면 | 씨드 | W_F 몫 닫힘 s (merged) | 전체 닫힘 s merged / main | 떠난 뒤 열림 s merged / main | "
      "교착 merged / main | 완료 s merged / main |")
print("|---|---|---|---|---|---|---|")
by = {(scene(r), r["seed"], r["tree"]): r for r in rows}
for sc in sorted({scene(r) for r in rows}):
    for seed in sorted({r["seed"] for r in rows}):
        a, b = by.get((sc, seed, "merged")), by.get((sc, seed, "main"))
        if not a or not b:
            continue
        print(f"| {sc} | {seed} | {a['dock_only_closed_wf_s']:.1f} | {a['closed_s']:.1f} / {b['closed_s']:.1f} | "
              f"{a['open_after_s']} / {b['open_after_s']} | {a['deadlock']} / {b['deadlock']} | "
              f"{a['finished_t']} / {b['finished_t']} |")
