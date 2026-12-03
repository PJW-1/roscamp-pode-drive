"""bag_window.py가 낸 JSON에서 run_5 원인 분석에 쓴 값을 뽑아 적는다.

    bag_facts.py <window.json>
"""
import json
import math
import sys

rows = json.load(open(sys.argv[1]))


def at(topic, t):
    best = None
    for r in rows:
        if r["topic"] == topic and r["t"] <= t:
            best = r
    return best


print("## 로봇 참 자세(시뮬 truth), 관제 기록 시각 기준")
for t in (196.3, 201.5, 208.4, 210.5, 211.2, 215.0, 220.1, 231.5, 241.1):
    parts = []
    for rb in ("pode1", "pode2", "pode3"):
        p = at(f"/{rb}/sim/truth", t)
        parts.append(f"{rb} ({p['x']:.3f}, {p['y']:.3f}, yaw {p['yaw']:.2f})")
    print(f"{t:6.1f} " + " | ".join(parts))

print("\n## pode3 cmd_vel: 1 s 넘게 끊긴 구간")
ts = [r["t"] for r in rows if r["topic"] == "/pode3/cmd_vel"]
for a, b in zip(ts, ts[1:]):
    if b - a > 1.0:
        print(f"  {a:.2f} → {b:.2f} ({b - a:.1f} s 동안 메시지 없음)")
for r in rows:
    if r["topic"] == "/pode3/cmd_vel" and 196.0 <= r["t"] <= 196.4 or r["topic"] == "/pode3/cmd_vel" and 211.0 <= r["t"] <= 211.4:
        print(f"  {r['t']:.2f} v {r['v']:+.3f} w {r['w']:+.3f}")

print("\n## pode3 RobotState 바뀐 때(state, current_goal)")
prev = None
for r in rows:
    if r["topic"] == "/pode3/state":
        k = (r["msg"]["state"], r["msg"]["current_goal"])
        if k != prev:
            print(f"  {r['t']:.2f} {k}")
            prev = k

print("\n## pode3 스캔(200 s 근처): 가장 가까운 점")
sc = min((r for r in rows if r["topic"] == "/pode3/scan"), key=lambda r: abs(r["t"] - 200.0))
pts = [(v, sc["angle_min"] + i * sc["inc"]) for i, v in enumerate(sc["ranges"]) if v is not None]
v, a = min(pts)
print(f"  t {sc['t']}: {v} m, 라이다 기준 {math.degrees(a):.0f}도, 0.25 m 안 점 {sum(1 for x, _ in pts if x < 0.25)}개")
