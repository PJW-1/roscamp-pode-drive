"""fleet_record에서 로봇 하나의 상태(ST) · 명령 · 사건을 시각 구간으로 뽑는다: python3 robot_window.py <fleet_record.jsonl> <로봇> <t0> <t1>"""
import json, sys
p, robot, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
for line in open(p):
    r = json.loads(line)
    t = r.get("t")
    if t is None or not (t0 <= t <= t1):
        continue
    if r.get("in") == "on_robot_state" and r["args"][0] == robot:
        a = r["args"]
        print("ST", round(t, 2), [x if not isinstance(x, float) else round(x, 3) for x in a[:6]])
    elif r.get("robot") == robot and r.get("out") in ("EventOut", "MoveCmd", "DockCmd"):
        print(r.get("out"), round(t, 2), r.get("code", r.get("target_id")), str(r.get("detail", ""))[:120])
    elif r.get("robot") == robot and "out" in r:
        print("OUT", round(t, 2), json.dumps(r)[:200])
