"""12-06 recheck/cap_timeline.py 사본(경로만 바꾸고 판 RTF를 더함). per leg: stop time (cap_check definition), first wait_start, wait_cap event, t_end (sim s)."""
import glob, json, os, sys
WT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))  # 12-07 네이티브 경로
sys.path.insert(0, WT + "/results/2026-12-06/people_stop_v3_gz")
sys.path.insert(0, WT + "/tools/nav_bench")
import cap_check as cc
import people_report as pr
cfg = pr.mv.load(WT + "/tools/nav_bench/people_stop.yaml")
r = lambda v: None if v is None else round(v, 2)
for d in sys.argv[1:]:
    for path in sorted(glob.glob(os.path.join(d, "p_long_*.json"))):
        rec = json.load(open(path))
        t0, t1 = rec["t_start"], rec["t_end"]
        truth = pr.mt.within(rec["truth"], t0, t1)
        names = rec.get("movers_names", [])
        people = [(i, cfg["movers"][n]) for i, n in enumerate(names) if n.startswith("p_")]
        first, st = cc.stop_index(rec, truth, people)
        ts = st[1] if st else None
        ev = [(x[1].get("event"), x[1].get("t"), x[1].get("waited")) for x in rec.get("people_diag") or []
              if x[1].get("event") in ("wait_start", "wait_cap", "wait_end")]
        ws = next((e[1] for e in ev if e[0] == "wait_start"), None)
        wc = next((e[1] for e in ev if e[0] == "wait_cap"), None)
        we = next((e[1] for e in ev if e[0] == "wait_end"), None)
        print(d.split("/")[-2], os.path.basename(path), rec["status"],
              "dur", r(t1 - t0), "stop", r(ts - t0) if ts else None,
              "wait_start", r(ws - t0) if ws else None, "wait_cap", r(wc - t0) if wc else None,
              "wait_end", r(we - t0) if we else None, "end-stop", r(t1 - ts) if ts else None,
              "cap-stop", r(wc - ts) if (wc and ts) else None, "end-cap", r(t1 - wc) if wc else None,
              "end-wait_end", r(t1 - we) if we else None,
              "rtf", r((t1 - t0) / rec["wall_s"]) if rec.get("wall_s") else None)
