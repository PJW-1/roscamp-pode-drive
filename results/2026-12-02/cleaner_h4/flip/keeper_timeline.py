"""pode1의 Q2 다리에서 keeper 판단 · 관제 사건 · 로봇 자리를 시간순으로 찍는다.

쓰는 법: python3 keeper_timeline.py <판 폴더> [로봇=pode1] [앞 s=2] [뒤 s=28]
keeper 로그의 시각은 벽시계다. fleet_record의 시뮬 시각과 맞추려고 launch.log의 첫 /clock 뒤 벽시계-시뮬 차이를
로봇 nav 로그가 아니라 관제 기록의 Q2 주문 시각과 그 주문을 받은 pode_fsm 로그로 맞춘다(없으면 실시간 비율 1로 본다).
"""
import json
import re
import sys
from pathlib import Path

run = Path(sys.argv[1])
robot = sys.argv[2] if len(sys.argv) > 2 else "pode1"
before, after = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0, float(sys.argv[4]) if len(sys.argv) > 4 else 28.0

rec = [json.loads(line) for line in open(run / "fleet_record.jsonl") if line.startswith("{")]
rec = [r for r in rec if "t" in r]
sent = next(r for r in rec if r.get("out") == "EventOut" and r.get("robot") == "pode1" and r["t"] > 190
            and r["code"] == "ORDER_SENT" and "base to Q2" in r.get("detail", ""))
order, detail = sent["t"], sent["detail"]
# 벽시계 ↔ 시뮬: 관제 노드가 같은 사건을 찍은 로그 줄에서 맞춘다
wall0 = None
pat = re.compile(r"\[(\d+\.\d+)\] \[[\w.]+\]: (.*)")
lines = []
for line in open(run / "launch.log", errors="replace"):
    m = pat.search(line)
    if m:
        lines.append((float(m.group(1)), line))
for wall, line in lines:
    if "ORDER_SENT" in line and detail in line:
        wall0 = wall - order
if wall0 is None:
    first = next(w for w, line in lines if "fleet_manager" in line)
    wall0 = first - rec[0]["t"]
    print("# no ORDER_SENT line in launch.log: aligned by the first fleet_manager line (rough)")
rows = []
for wall, line in lines:
    t = wall - wall0
    if order - before <= t <= order + after and f"[{robot}.plan_keep]" in line:
        rows.append((t, "KEEPER " + line.split("]: ", 1)[1].strip()))
state = {}
for r in rec:
    t = r["t"]
    if not order - before <= t <= order + after:
        continue
    if r.get("out") == "EventOut" and (r.get("robot") in (robot, "pode3") or r["code"].startswith("CLEAN")) \
            and r["code"] != "CLEAN_SENT":
        rows.append((t, f"EVENT {r['code']} {r.get('robot')} {r.get('detail', '')[:120]}"))
    elif r.get("in") == "on_move_plan" and r["args"][0] == robot:
        pts = r["args"][3]
        rows.append((t, "PLAN " + ("cleared" if not pts else
                                   f"n={len(pts)} " + " ".join(f"({x:.2f},{y:.2f})" for x, y in pts))))
    elif r.get("in") == "on_robot_state" and r["args"][0] in (robot, "pode3", "pode2"):
        a = r["args"]
        k = (a[0], int(t))
        if k not in state:
            state[k] = 1
            rows.append((t, f"POSE {a[0]} ({a[1]:.2f},{a[2]:.2f}) yaw {a[3]:.2f} {a[4]}"))
print(f"# {run.name}: Q2 order at sim {order:.1f}")
for t, text in sorted(rows):
    print(f"{t:7.1f} (+{t - order:5.1f}) {text}")
