"""Q2 주문 뒤 30 s 동안 pode1-pode2 발자국 최소 틈을 판마다, 그리고 한 판의 시간순 자리를 찍는다.

쓰는 법: python3 pair_window.py <판 폴더 루트> [자세히 볼 판 이름 또는 -] [결과 폴더=이 폴더]   (ROS를 source하고 PYTHONPATH=pc/fleet_core)
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "cleaner_v7_stuck" / "gz"))
import analyze_gz as gz  # noqa: E402

root, detail = Path(sys.argv[1]), sys.argv[2] if len(sys.argv) > 2 else ""
OUT = Path(sys.argv[3]) if len(sys.argv) > 3 else HERE
out = []
for run in sorted((p for p in root.iterdir() if p.is_dir() and (p / "bag").exists()), key=lambda p: int(p.name.split("_")[0])):
    rec = [json.loads(line) for line in open(run / "fleet_record.jsonl") if line.startswith("{")]
    order = next(r["t"] for r in rec if r.get("out") == "EventOut" and r.get("robot") == "pode1" and r.get("t", 0) > 190
                 and r["code"] == "ORDER_SENT" and "base to Q2" in r.get("detail", ""))
    tr = gz.truth(run / "bag")
    a = [row for row in tr["pode1"] if order <= row[0] <= order + 30]
    b = tr["pode2"]
    best, j = (math.inf, None, None, None), 0
    rows = []
    for t, x, y, yaw in a:
        while j + 1 < len(b) and abs(b[j + 1][0] - t) <= abs(b[j][0] - t):
            j += 1
        _, x2, y2, yaw2 = b[j]
        gap = gz.poly_gap(gz.body(x, y, yaw), gz.body(x2, y2, yaw2))
        if gap < best[0]:
            best = (gap, t, (x, y), (x2, y2))
        rows.append((t, x, y, yaw, x2, y2, yaw2, gap))
    out.append({"run": run.name, "order_t": order, "min_gap_m": round(best[0], 4), "t": round(best[1], 2),
                "after_order_s": round(best[1] - order, 1), "pode1": [round(v, 3) for v in best[2]],
                "pode2": [round(v, 3) for v in best[3]]})
    print(out[-1])
    if run.name == detail:
        last = None
        for t, x, y, yaw, x2, y2, yaw2, gap in rows:
            if last is None or t - last >= 0.5:
                last = t
                print(f"  {t:7.2f} pode1 ({x:.3f},{y:.3f}) yaw {yaw:5.2f} | pode2 ({x2:.3f},{y2:.3f}) yaw {yaw2:5.2f} | gap {gap:.3f}")
        for r in rec:
            if r.get("out") == "EventOut" and order <= r.get("t", 0) <= order + 30 and r.get("robot") in ("pode1", "pode2"):
                print(f"  EVENT {r['t']:7.1f} {r['code']} {r['robot']} {r.get('detail', '')[:110]}")
(OUT / "pair_window.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
