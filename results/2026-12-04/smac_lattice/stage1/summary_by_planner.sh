J=$HOME/gz_runs/smac_lattice_2026-12-04/stage1/judge
python3 - "$J" <<'PY'
import csv, sys, statistics as st
rows = list(csv.DictReader(open(sys.argv[1] + "/legs.csv")))
def m(v):
    v = [float(x) for x in v]
    return f"{st.mean(v):.2f}±{(st.stdev(v)/len(v)**0.5 if len(v)>1 else 0):.2f}"
for sc in ("f_cart", "hall_cart", "e3_box"):
    for pl in sorted({r["planner"] for r in rows}):
        g = [r for r in rows if r["scene"] == sc and r["planner"] == pl]
        if not g: continue
        ok = sum(r["ok"] == "True" for r in g)
        print(sc, pl, f"n={len(g)} ok={ok} stop={m([r['stop_s'] for r in g])} time={m([r['time_s'] for r in g])} path={m([r['path_m'] for r in g])} body_min={min(float(r['body_min_m']) for r in g):.3f}/{st.mean(float(r['body_min_m']) for r in g):.3f} blocked={sum(int(r['blocked']) for r in g)} coll={sum(int(r['collisions']) for r in g)} rtf_min={min(float(r['rtf']) for r in g):.3f} turn={m([r['turn_s'] for r in g])} dori={sum(int(r['doridori']) for r in g)}")
        bad = [(r["cell"], r["repeat"], r["status"], r["end_err_m"][:5]) for r in g if r["ok"] != "True"]
        if bad: print("   failed:", bad)
PY
