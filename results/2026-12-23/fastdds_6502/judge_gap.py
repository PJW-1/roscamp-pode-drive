"""W6 채점(criteria.md): judge_gap.py <결과 폴더> <이름...>. 상황이 만들어졌는지 먼저 보고, 복구 채점(judge_recover.py)과 함께 본다."""
import glob, json, sys
out, good = sys.argv[1], 0
for name in sys.argv[2:]:
    o = f"{out}/{name}"; ev = [json.loads(x) for x in open(f"{o}/nav_gap.jsonl")]; infos = sorted(glob.glob(f"{o}/hang/*/info.json"))
    at = {e["ev"]: e for e in ev if e["ev"] in ("cut", "new_goal", "link", "new_goal_end")}
    old = [e for e in ev if e["ev"] == "answered" and "cut" in at and at["cut"]["t"] < e["t"] < at.get("new_goal", {"t": 0})["t"] and not e["goal_left"]]
    made = len({e["server"] for e in old}) == 3 and at.get("new_goal", {}).get("accepted") and at.get("link", {}).get("goal_left") and at["link"]["v"] == 0.0
    # 관제가 heartbeat를 정말 끊었다 이었는지: 이은 때는 관제의 기록으로 본다
    hb = [json.loads(x) for x in open(f"{o}/fleet.jsonl")]; off = next((e["t"] for e in hb if e["ev"] == "heartbeat" and not e["on"]), None)
    on = next((e["t"] for e in hb if e["ev"] == "heartbeat" and e["on"] and off and e["t"] > off), None)
    made = made and off and on and off < at["new_goal"]["t"] < on and on - off > 1.5
    if not made: print(name, "상황이 만들어지지 않음"); continue
    if not infos: print(name, "미달: 다시 띄우지 않음"); continue
    i, link, bad = json.load(open(infos[0])), on, []
    end = at.get("new_goal_end", {"t": 9e99})["t"]
    if end > i["killed_at"]: bad.append("새 목표가 남은 채 끔")
    fresh = {e["server"] for e in ev if e["ev"] == "answered" and link < e["t"] < i["killed_at"] and not e["goal_left"]}
    if len(fresh) != 3: bad.append(f"이어진 뒤 목표가 없다는 새 답 {len(fresh)}/3")
    good += not bad
    print(name, "통과" if not bad else "미달: " + ", ".join(bad), f"| 끊은 시간 {on - off:.1f} s, 이어진 뒤 새 목표가 끝난 때 {'안 끝남' if end > 9e98 else f'+{end - link:.1f} s'}, 끔 +{i['killed_at'] - link:.1f} s")
print(f"통과 {good}/{len(sys.argv) - 2}")
