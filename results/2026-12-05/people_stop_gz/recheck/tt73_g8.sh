python3 - <<'PY'
import csv, statistics as st, math, os
def rows(d, sc):
    return [r for r in csv.DictReader(open(os.path.expanduser(f"~/gz_runs/{d}/people.csv"))) if r["scenario"] == sc]
for sc in ("p_none", "p_box", "p_pass", "p_stand"):
    a = [float(r["time_s"]) for r in rows("people_on", sc)]
    b = [float(r["time_s"]) for r in rows("people_off", sc)]
    if not b:
        print(sc, "on mean", round(st.mean(a), 3), "no off"); continue
    se = math.sqrt(st.variance(a) / len(a) + st.variance(b) / len(b))
    print(sc, "on", round(st.mean(a), 3), "off", round(st.mean(b), 3), "diff", round(st.mean(a) - st.mean(b), 3), "SE", round(se, 3), "2SE", round(2 * se, 3), "ok on/off", sum(r["ok"] == "True" for r in rows("people_on", sc)), sum(r["ok"] == "True" for r in rows("people_off", sc)))
PY
