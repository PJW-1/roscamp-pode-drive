"""pode1의 Q2 다리에서 keeper가 길을 바꾸거나 붙잡은 판단마다, 그때 로봇들의 참 자세와 막힌 칸까지의 거리를 적는다.

쓰는 법: python3 keeper_changes.py <판 폴더 루트> [결과 폴더=이 폴더]   (ROS를 source하고 PYTHONPATH=pc/fleet_core)
판마다 한 줄씩: 시뮬 시각(Q2 주문 뒤 s), keeper 로그, 새 길 · 붙잡은 길 길이, 막힌 칸, 그 칸에서 청소 로봇 · pode2의
발자국(참 자세)까지의 거리, 그때 청소 로봇 · pode1의 참 자리. flip/keeper_changes.md와 .json을 쓴다.
"""
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "cleaner_v7_stuck" / "gz"))
import analyze_gz as gz  # noqa: E402

LOG = re.compile(r"\[(\d+\.\d+)\] \[[\w.]+\]: (.*)")
CHANGED = re.compile(r"changed the route: new plan ([\d.]+) m, old ([\d.]+) m \((.*)\)")
KEPT = re.compile(r"kept the route: new plan ([\d.]+) m by another way, kept ([\d.]+) m")
BLOCK = re.compile(r"blocked at \((-?[\d.]+), (-?[\d.]+)\) (.*)")


def at(track, t):
    """참 자세 목록에서 t에 가장 가까운 것."""
    return min(track, key=lambda row: abs(row[0] - t))


def point_poly(p, poly):
    return min(gz.point_seg(p, a, b) for a, b in zip(poly, poly[1:] + poly[:1]))


def one(run):
    rec = [json.loads(line) for line in open(run / "fleet_record.jsonl") if line.startswith("{")]
    rec = [r for r in rec if "t" in r]
    sent = next(r for r in rec if r.get("out") == "EventOut" and r.get("robot") == "pode1" and r["t"] > 190
                and r["code"] == "ORDER_SENT" and "base to Q2" in r.get("detail", ""))
    done = next(r["t"] for r in rec if r.get("out") == "EventOut" and r.get("robot") == "pode1"
                and r["t"] > sent["t"] and r["code"] == "SEGMENT_DONE" and "to Q2" in r.get("detail", ""))
    lines = [(float(m.group(1)), m.group(2), line) for line in open(run / "launch.log", errors="replace")
             for m in [LOG.search(line)] if m]
    wall0 = next(w for w, text, _ in lines if "ORDER_SENT" in text and sent["detail"] in text) - sent["t"]
    tr = gz.truth(run / "bag")
    rows = []
    for wall, text, line in lines:
        t = wall - wall0
        if not sent["t"] <= t <= done or "[pode1.plan_keep]" not in line:
            continue
        row = {"t": round(t, 1), "after_order_s": round(t - sent["t"], 1)}
        c, k = CHANGED.search(text), KEPT.search(text)
        if c:
            row.update(what="changed", new_m=float(c.group(1)), old_m=float(c.group(2)), reason=c.group(3))
        elif k:
            row.update(what="kept", new_m=float(k.group(1)), old_m=float(k.group(2)), reason="")
        else:
            continue
        for name in ("pode1", "pode2", "pode3"):
            _, x, y, yaw = at(tr[name], t)
            row[name] = (round(x, 3), round(y, 3), round(yaw, 2))
        b = BLOCK.search(row["reason"])
        if b:
            cell = (float(b.group(1)), float(b.group(2)))
            row["blocked_cell"] = cell
            for name in ("pode2", "pode3"):
                x, y, yaw = row[name]
                row[f"cell_to_{name}_m"] = round(point_poly(cell, gz.body(x, y, yaw)), 3)
        rows.append(row)
    return {"run": run.name, "order_t": sent["t"], "arrive_after_s": round(done - sent["t"], 1), "rows": rows}


def main(root, out_dir=HERE):
    runs = sorted((p for p in root.iterdir() if p.is_dir() and (p / "fleet_record.jsonl").exists()),
                  key=lambda p: int(p.name.split("_")[0]))
    out = [one(run) for run in runs]
    (out_dir / "keeper_changes.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    text = ["| 판 | 주문 뒤 s | keeper | 새 길 m | 붙잡은(남은) 길 m | 이유 | 막힌 칸 | 칸 → 청소 발자국 m | 칸 → pode2 발자국 m "
            "| 청소 참 자리 | pode1 참 자리 |", "|" + "---|" * 11]
    for o in out:
        for r in o["rows"]:
            cell = r.get("blocked_cell")
            text.append(f"| {o['run']} | {r['after_order_s']} | {r['what']} | {r['new_m']} | {r['old_m']} "
                        f"| {r['reason']} | {cell or ''} | {r.get('cell_to_pode3_m', '')} "
                        f"| {r.get('cell_to_pode2_m', '')} | ({r['pode3'][0]}, {r['pode3'][1]}) "
                        f"| ({r['pode1'][0]}, {r['pode1'][1]}) |")
        text.append(f"| {o['run']} | {o['arrive_after_s']} | Q2 도착 | | | | | | | | |")
    (out_dir / "keeper_changes.md").write_text("\n".join(text) + "\n", encoding="utf-8")
    print("\n".join(text))


if __name__ == "__main__":
    main(Path(sys.argv[1]), *(Path(a) for a in sys.argv[2:3]))
