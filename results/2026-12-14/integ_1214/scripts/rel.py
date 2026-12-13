"""도크 구역을 놓은 순간 앞 로봇의 자리와 구역까지 거리. 사용: rel.py <판 폴더>..."""
import csv, sys, bisect, math
RECTS = {"OUT_DOCK": None, "WORK_DOCK": (1.78, 0.395, 1.98, 0.63)}
def gap(x, y, r):
    dx = max(r[0] - x, 0, x - r[2]); dy = max(r[1] - y, 0, y - r[3]); return math.hypot(dx, dy)
for run in sys.argv[1:]:
    pos = {}
    for row in csv.DictReader(open(f"{run}/robots.csv")):
        pos.setdefault(row["robot"], []).append((float(row["time_s"]), float(row["x"]), float(row["y"])))
    out = {"WORK_DOCK": [], "OUT_DOCK": []}
    import yaml, os
    for row in csv.DictReader(open(f"{run}/zones.csv")):
        z = row["zone"]
        if z not in out: continue
        old = set(filter(None, row["old_holder"].split(","))); new = set(filter(None, row["new_holder"].split(",")))
        for r in old - new:
            t = float(row["time_s"]); P = pos[r]; k = min(bisect.bisect_left([p[0] for p in P], t), len(P) - 1)
            out[z].append((t, r, P[k][1], P[k][2]))
    print("==", run.split("/r1214/")[-1])
    for z, rows in out.items():
        if z == "WORK_DOCK":
            gs = [gap(x, y, RECTS[z]) for _, _, x, y in rows]
            print(f"  {z}: {len(rows)} releases, gap from zone at release mean {sum(gs)/max(len(gs),1):.3f} m max {max(gs or [0]):.3f}")
        else:
            xs = [x for _, _, x, _ in rows]
            print(f"  {z}: {len(rows)} releases, leaving robot x at release mean {sum(xs)/max(len(xs),1):.3f} max {max(xs or [0]):.3f}")
