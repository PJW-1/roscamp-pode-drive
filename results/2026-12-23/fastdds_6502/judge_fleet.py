"""관제까지 붙인 판 채점(criteria.md W4): judge_fleet.py <결과 폴더> <이름...>"""
import glob, json, sys
out, good = sys.argv[1], 0
for name in sys.argv[2:]:
    o = f"{out}/{name}"; bad = []; infos = sorted(glob.glob(f"{o}/hang/*/info.json"))
    if not infos: print(name, "교착 없음"); continue
    i = json.load(open(infos[0])); rec = [json.loads(x) for x in open(f"{o}/fleet.jsonl")]
    note = next((r["t"] for r in rec if r.get("code") == "FSM_RESTARTED"), None)
    bound = {r["detail"]: r["t"] for r in rec if r.get("code") == "ORDER_BOUND"}
    done = {r["order_id"]: (r["t"], r["status"]) for r in rec if r.get("out") == "ReportOrderCmd"}
    during = [k for k, t in bound.items() if t < i["killed_at"] and done.get(k, (9e99,))[0] > i["killed_at"]]
    after = [k for k, t in bound.items() if t > i["killed_at"] and done.get(k, (0, ""))[1] == "SHIPPED"]
    nav, fl, w, fsm = open(f"{o}/pids.txt").read().split(); new = open(f"{o}/fsm_after.txt").read().strip()
    if note is None: bad.append("관제가 재시작을 모름")
    if not after: bad.append("다음 주문을 끝내지 못함")
    if len(infos) != 1: bad.append(f"다시 띄우기 {len(infos)}번")
    if not new or new == fsm or len(open(f"{o}/alive.txt").readlines()) != 2: bad.append("프로세스가 기대와 다름")
    good += not bad
    print(name, "통과" if not bad else "미달: " + ", ".join(bad), f"| 판정 {i['silent_s']} s, 판정부터 끄기까지 {i['killed_at']-i['found_at']:.1f} s, 관제가 앎 +{(note or 0)-i['killed_at']:.1f} s, 도중이던 주문 {[(k, done.get(k, (0, '안 끝남'))[1]) for k in during]}, 그 뒤 받은 주문 출고 {after}")
print(f"통과 {good}/{len(sys.argv)-2}")
