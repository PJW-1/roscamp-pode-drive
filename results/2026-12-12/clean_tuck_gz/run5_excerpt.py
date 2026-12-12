"""5판 fleet_record.jsonl 발췌(README 3절 근거): pode3 사건 · 명령과 끝 10 s의 세 로봇 상태."""
import json
import sys

rec = [json.loads(l) for l in open(sys.argv[1], encoding="utf-8") if l.strip()]
print("# 5판 fleet_record.jsonl 발췌: pode3 EventOut(SEGMENT_DONE · ZONE_GRANTED 뺌)과 pode3에 간 명령, 끝 10 s의 세 로봇 상태")
for r in rec:
    if r.get("robot") == "pode3" and r.get("out") == "EventOut" and r.get("code") not in ("SEGMENT_DONE", "ZONE_GRANTED"):
        print(f"{r['t']:8.3f} EVENT {r['code']} {r.get('detail')}")
    elif r.get("robot") == "pode3" and r.get("out") in ("MoveCmd", "RetreatCmd", "DockCmd", "CancelCmd"):
        print(f"{r['t']:8.3f} CMD {r['out']} goal {r.get('goal_id')} target {r.get('target_id')}")
end = rec[-1]["t"]
for r in rec:
    if r.get("in") == "on_robot_state" and r["t"] >= end - 10:
        a = r["args"]
        print(f"{r['t']:8.3f} STATE {a[0]} ({a[1]:.3f}, {a[2]:.3f}) {a[4]}")
