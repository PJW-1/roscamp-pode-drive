import json, statistics as st, sys
d = json.load(open(sys.argv[1]))
runs = d["runs"]
lay = sys.argv[2] if len(sys.argv) > 2 else "v7"
base = {r["seed"]: r["orders_end"] for r in runs if r["kind"] == "no_cleaner" and r["layout"] == lay}
for cond in dict.fromkeys(r["condition"] for r in runs):
    rs = [r for r in runs if r["condition"] == cond]
    out = {"cond": cond, "n": len(rs), "stalled": sum(r["stalled_at"] is not None for r in rs),
           "orders_unfinished": sum(r["orders_end"] is None for r in rs), "viol": sum(len(r["violations"]) for r in rs),
           "orders_end_mean": round(st.mean(r["orders_end"] for r in rs if r["orders_end"] is not None), 1)}
    if rs[0]["kind"] != "no_cleaner":
        out["all_lines"] = sum(r["lines_done"] == r["lines_total"] for r in rs)
        out["all_lines_noskip_lapdone"] = sum(r["lap_s"] is not None and not r["skipped"] for r in rs)
        out["lap_unfinished"] = sum(r["lap_s"] is None for r in rs)
        out["lap_s_mean"] = round(st.mean(r["lap_s"] for r in rs if r["lap_s"] is not None), 1)
        out["covered"] = round(st.mean(r["covered_received"] for r in rs), 3)
        out["lines_total"] = rs[0]["lines_total"]
        ev = {}
        for r in rs:
            for k, v in r["clean_yield_events"].items(): ev[k] = ev.get(k, 0) + v
        out["events"] = ev
        out["stuck_runs"] = sum(r["clean_yield_events"]["CLEAN_STUCK"] > 0 for r in rs)
    if rs[0]["kind"] == "fleet":
        dl = [r["orders_end"] - base[r["seed"]] for r in rs if r["orders_end"] is not None]
        out["delay_mean/med/max"] = (round(st.mean(dl), 1), round(st.median(dl), 1), round(max(dl), 1))
        out["delay_gt20"] = sum(x > 20 for x in dl)
    print(out)
