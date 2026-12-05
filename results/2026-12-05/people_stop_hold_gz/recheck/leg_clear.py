"""기다림마다: 시작, 두 띠가 마지막으로 빈 때(그 뒤 계속 빔), 둘레가 마지막으로 빈 때, 끝과 까닭."""
import json, sys
from pathlib import Path
for f in sys.argv[1:]:
    rec = json.loads(Path(f).read_text(encoding="utf-8"))
    diag = [(t, d) for t, d in rec.get("people_diag", []) if isinstance(d, dict)]
    waits, cur = [], None
    for t, d in diag:
        if d.get("event") == "wait_start":
            cur = {"start": t, "rows": []}
        if cur is not None:
            cur["rows"].append((t, d))
        if d.get("event") == "wait_end" and cur is not None:
            cur["end"], cur["why"] = t, d.get("end_reason")
            waits.append(cur); cur = None
    if cur is not None:
        cur["end"], cur["why"] = None, "판 끝까지"
        waits.append(cur)
    out = []
    for w in waits:
        rows = w["rows"]
        def last_busy(pred):
            busy = [t for t, d in rows if pred(d)]
            return round(busy[-1] - w["start"], 2) if busy else None
        band = last_busy(lambda d: d.get("hit") or d.get("held_hit") or d.get("now_hit"))
        ring = last_busy(lambda d: d.get("around_hit"))
        out.append(f"start {w['start']:.2f} band_busy_until +{band} ring_busy_until +{ring} "
                   f"end +{None if w['end'] is None else round(w['end'] - w['start'], 2)} why {w['why']}")
    print(Path(f).name, rec["status"], "|", " || ".join(out))
