"""마지막 기다림(판 끝까지 안 풀린 것) 동안 띠(hit · held_hit · now_hit)와 둘레(around_hit)가 비었던 가장 긴 구간(초).
띠만 빈 구간, 둘레만 빈 구간, 둘 다 빈 구간을 따로 잰다."""
import json, sys
from pathlib import Path
for f in sys.argv[1:]:
    rec = json.loads(Path(f).read_text(encoding="utf-8"))
    diag = [(t, d) for t, d in rec.get("people_diag", []) if isinstance(d, dict)]
    st = max((k for k, (t, d) in enumerate(diag) if d.get("event") == "wait_start"), default=None)
    if st is None:
        print(Path(f).name, "no wait"); continue
    rows = diag[st:]
    def longest(pred):
        best, run0 = 0.0, None
        for t, d in rows:
            if pred(d):
                run0 = t if run0 is None else run0
                best = max(best, t - run0)
            else:
                run0 = None
        return round(best, 2)
    band = lambda d: not (d.get("hit") or d.get("held_hit") or d.get("now_hit"))
    ring = lambda d: not d.get("around_hit")
    print(Path(f).name, rec["status"], "wait from", round(rows[0][0], 2), "rows", len(rows),
          "longest clear: band", longest(band), "ring", longest(ring), "both", longest(lambda d: band(d) and ring(d)))
