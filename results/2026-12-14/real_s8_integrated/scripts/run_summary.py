# 8단계 run1 관제 기록(jsonl)에서 사건 시간표 · 코드별 수 · 청소 로봇 기다림 · O 출발 경로를 뽑는다
import json, sys, time, math
from collections import Counter, defaultdict

rows = [json.loads(l) for l in open(sys.argv[1])]
ev = [r for r in rows[1:] if r.get("out") == "EventOut"]
st = [r for r in rows[1:] if r.get("in") == "on_robot_state"]
hm = lambda t: time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t * 10) % 10}"
t0 = ev[0]["t"]
KEY = ("ORDER_BOUND", "ORDER_SENT", "DOCKED", "DOCK_FAILED", "DOCK_FRONT", "CLEAN_LAP", "CLEAN_LAPS_END",
       "CLEAN_HOME", "CLEAN_AT_HOME", "CLEAN_LINE_SKIPPED", "CLEAN_LINE_WAIT", "CLEAN_LINE_AHEAD", "CLEAN_AVOID",
       "CLEAN_STUCK", "BLOCKED", "NO_START", "GOAL_RETRY", "REROUTE", "ZONE_MARKED_BLOCKED", "LOCAL_YIELD",
       "QUARANTIN", "STANDBY", "DOCK_QUEUED", "LANE_DIRECTION", "PARK")
out = sys.argv[2]
with open(f"{out}/timeline.txt", "w") as f:
    for r in ev:
        if r["code"].startswith(KEY):
            f.write(f"{hm(r['t'])} +{r['t'] - t0:6.1f} {r['robot']:<6} {r['code']:<24} {r['detail']}\n")
cnt = defaultdict(Counter)
for r in ev:
    cnt[r["robot"]][r["code"]] += 1
with open(f"{out}/event_counts.txt", "w") as f:
    for rb in sorted(cnt):
        f.write(f"== {rb}\n" + "".join(f"{n:5d} {c}\n" for c, n in cnt[rb].most_common()))
# 청소 로봇이 남 때문에 선 시간: CLEAN_LINE_WAIT부터 다음 CLEAN_SENT까지
waits, w0 = [], None
for r in ev:
    if r["robot"] != "pode2":
        continue
    if r["code"] == "CLEAN_LINE_WAIT" and w0 is None:
        w0 = r
    elif r["code"] == "CLEAN_SENT" and w0 is not None:
        waits.append((w0["t"], r["t"] - w0["t"], w0["detail"])); w0 = None
with open(f"{out}/cleaner_waits.txt", "w") as f:
    for t, d, why in waits:
        f.write(f"{hm(t)} {d:5.1f} s  {why}\n")
    f.write(f"합계 {sum(d for _, d, _ in waits):.1f} s, {len(waits)}번\n")
# O 출발: OUTBOUND 도킹 뒤 처음 y 0.665 아래로 내려갈 때까지의 자세(관제가 받은 보고 자세)
docked_o = [r["t"] for r in ev if r["code"] == "DOCKED" and "OUTBOUND" in r["detail"]]
with open(f"{out}/o_exit.txt", "w") as f:
    f.write("O 도크 (0.213, 0.887), 서쪽 벽 x 0. 넘침 = 내려가는 줄(y 0.80~0.665)에서 x 0.20보다 서쪽으로 간 거리\n")
    for td in docked_o:
        seg = [r for r in st if r["args"][0] == "pode3" and r["t"] > td]
        path = []
        for r in seg:
            x, y = r["args"][1], r["args"][2]
            path.append((r["t"], x, y))
            if y < 0.6:
                break
        if not path:
            continue
        minx = min(x for _, x, _ in path)
        desc = [(x, y) for _, x, y in path if 0.665 <= y <= 0.80]
        over = max((0.20 - x for x, _ in desc), default=float("nan"))
        east = max((x - 0.20 for x, _ in desc), default=float("nan"))
        f.write(f"{hm(td)} 도킹 뒤 {path[-1][0] - td:5.1f} s 동안: 최소 x {minx:.3f}(벽 틈 = 중심 x − 반지름 0.08 = {minx - 0.08:.3f} m), "
                f"내려가는 줄 서쪽 넘침 {over * 100:+.1f} cm · 동쪽 {east * 100:+.1f} cm(보고 {len(desc)}개)\n")
print(open(f"{out}/event_counts.txt").read())
print(open(f"{out}/cleaner_waits.txt").read())
print(open(f"{out}/o_exit.txt").read())
