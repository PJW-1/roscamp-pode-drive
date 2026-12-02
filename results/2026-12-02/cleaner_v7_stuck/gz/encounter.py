"""가운데 통로 만남(시뮬 195~216 s) 판별 표. python3 encounter.py <판 폴더 루트> <analyze_gz.py가 낸 summary.json>

pode1이 Q2로 가는 주문을 받은 뒤 청소 로봇이 가운데 통로 안(y > 0.5)으로 비키라는 명령을 받은 판을 "만남"으로 센다.
적는 것: 주문 시각, 그 비킴 명령 시각과 자리, 그때 관제가 받은 두 로봇 자리, pode1이 RECOVERING(wait)을 처음 보고한 x,
참 자세로 잰 pode1-pode3 발자국 최소 틈과, 발자국 변이 엇갈린 표본이 이어진 시간의 합(summary.json의 meetings.touch_s).
"""
import json
import sys
from pathlib import Path

ROOT, SUMMARY = Path(sys.argv[1]), json.loads(Path(sys.argv[2]).read_text(encoding="utf-8"))
print("| 판 | pode1 주문 s | 통로 안으로 비킴 명령 s · 자리 | 그때 pode1 · 청소 자리(관제가 받은 값) "
      "| pode1이 선 x | 발자국 최소 틈 m | 겹친 시간 s |")
print("|---|---|---|---|---|---|---|")
for row in SUMMARY:
    sent = aisle = stop = None
    pos = {}
    for line in (ROOT / row["run"] / "fleet_record.jsonl").open(encoding="utf-8"):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        t = r.get("t", 0)
        if not 190 <= t <= 222:
            continue
        if r.get("in") == "on_robot_state":
            a = r["args"]
            pos[a[0]] = (round(a[1], 3), round(a[2], 3))
            if a[0] == "pode1" and aisle and stop is None and a[4] == "RECOVERING":
                stop = round(a[1], 3)
        elif r.get("out") == "EventOut" and r["code"] == "ORDER_SENT" and r.get("robot") == "pode1" and sent is None and "base to Q2" in r["detail"]:
            sent = round(t, 1)
        elif (r.get("out") == "EventOut" and r["code"] == "CLEAN_YIELD" and sent and aisle is None
              and "stands in pode1's way" in r["detail"]):
            spot = r["detail"][r["detail"].find("to (") + 3:r["detail"].find(")") + 1]
            if float(spot.strip("()").split(",")[1]) > 0.5:
                aisle = (round(t, 1), spot, pos.get("pode1"), pos.get("pode3"))
    meet = [m for m in row["meetings"] or [] if m["pair"] == "pode1-pode3" and 195 <= m["t0"] <= 235]
    gap = min((m["gap_m"] for m in meet), default=None)
    touch = sum(m["touch_s"] for m in meet)
    if aisle is None:
        print(f"| {row['run']} | {sent} | 없음 | - | - | - | - |")
    else:
        print(f"| {row['run']} | {sent} | {aisle[0]} · {aisle[1]} | {aisle[2]} · {aisle[3]} | {stop} "
              f"| {'2 cm 넘음' if gap is None else gap} | {round(touch, 2) if touch else 0} |")
