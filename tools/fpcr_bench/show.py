"""판 하나의 기록을 사람이 읽게 펼친다(손 확인용).

  python3 show.py RUN_DIR CASE TRIAL
  python3 show.py RUN_DIR --find h1|h2|unaccepted [--limit 3]
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from analyze import LOG_RE, TERMINAL, classify  # noqa: E402

NAMES = {1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING", **TERMINAL}


def show(rec, log_lines):
    c = classify(rec)
    print(f"== {rec['variant']} {rec['case']} #{rec['trial']}  판정 {c}")
    print(f"   B MoveTo {rec.get('b_moveto')}  A MoveTo {rec.get('a_moveto')}  "
          f"obs_end {rec.get('obs_end')}  cancel→B {rec.get('cancel_to_b_s')}")
    for g in rec.get("goals", []):
        if g["first"] < -3.0:
            continue
        st = ", ".join(f"{t:+.3f} {NAMES.get(s, s)}" for t, s in g["st"])
        print(f"   goal {g['id']} known={g['known']} first {g['first']:+.3f} "
              f"fb {g['fb_first']}..{g['fb_last']} n={g['fb_n']} | {st}")
    print(f"   cmd_vel 0 아님(앞 8): {rec.get('cmd_nonzero', [])[:8]}")
    w = rec.get("wall") or {}
    if w.get("b"):
        for t, line in log_lines:
            if w["b"] - 0.3 <= t <= w["clean_end"]:
                print(f"   log {t - w['b']:+.3f} {line[:200]}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("case", nargs="?")
    ap.add_argument("trial", nargs="?", type=int)
    ap.add_argument("--find")
    ap.add_argument("--limit", type=int, default=3)
    a = ap.parse_args()
    run = Path(a.run)
    recs = [json.loads(x) for x in open(run / "trials.jsonl", encoding="utf-8") if x.strip()]
    log_lines = []
    for line in open(run / "stack.log", encoding="utf-8", errors="replace"):
        m = LOG_RE.search(line.strip())
        if m and ("controller_server" in m.group(3) or "pode_fsm" in m.group(3)):
            log_lines.append((float(m.group(2)), f"{m.group(3)}: {m.group(4)}"))
    shown = 0
    for r in recs:
        if r["case"] == "single":
            continue
        if a.find:
            if not classify(r).get(a.find):
                continue
        elif r["case"] != a.case or r["trial"] != a.trial:
            continue
        show(r, log_lines)
        shown += 1
        if shown >= a.limit:
            break


if __name__ == "__main__":
    main()
