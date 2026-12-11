"""Q2로 가다 BLOCKED_WAIT가 된 로봇이 다음 지시(ORDER_UPDATED/ORDER_SENT/SEGMENT_DONE)를 받기까지의 시간.

사건 기록만 쓴다(근사). 다른 로봇이 3 s 안에 'W_F' DOCK_FRONT를 냈으면 'W_F 곁'으로 센다.
python waits.py out/merged.jsonl out/main.jsonl
"""
import json
import statistics as st
import sys
from collections import defaultdict

NEXT = ("ORDER_UPDATED", "ORDER_SENT", "SEGMENT_DONE")
agg = defaultdict(list)
for p in sys.argv[1:]:
    for line in open(p, encoding="utf-8"):
        r = json.loads(line)
        ev = r["events"]
        t1 = r["t0"] + r["dur"]
        for i, (te, rob, code, detail) in enumerate(ev):
            if code != "BLOCKED_WAIT" or "to Q2" not in detail:
                continue
            nxt = next((e[0] for e in ev[i + 1:] if e[1] == rob and e[2] in NEXT), None)
            wf = any(e[2] == "DOCK_FRONT" and "W_F" in e[3] and e[1] != rob and te - 3 <= e[0] <= te + 1
                     for e in ev)
            key = (r["tree"], f"x={r['pos'][0]:.2f} {r['t0']:.0f}~{t1:.0f}s", "W_F 곁" if wf else "그 밖")
            agg[key].append((None if nxt is None else round(nxt - te, 1), nxt is not None and nxt < t1))

print("| 트리 | 장면 | 막힌 때 | 건수 | 다음 지시까지 s 평균 / 최대 | 사람이 있는 동안 다시 움직인 건 | 창 안에서 다음 지시 못 봄 |")
print("|---|---|---|---|---|---|---|")
for k in sorted(agg, key=lambda k: (k[1], k[0], k[2])):
    v = agg[k]
    d = [x for x, _ in v if x is not None]
    print(f"| {k[0]} | {k[1]} | {k[2]} | {len(v)} | "
          f"{(f'{st.mean(d):.1f} / {max(d):.1f}') if d else '-'} | {sum(b for _, b in v)} | "
          f"{sum(1 for x, _ in v if x is None)} |")
