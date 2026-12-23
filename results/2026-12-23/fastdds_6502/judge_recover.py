"""복구 판 채점(criteria.md W1): judge_recover.py <결과 폴더> <이름...>"""
import glob, json, re, sys
out, ok_all = sys.argv[1], 0
for name in sys.argv[2:]:
    o = f"{out}/{name}"; bad = []
    ev = [json.loads(x) for x in open(f"{o}/fleet.jsonl")]
    infos = sorted(glob.glob(f"{o}/hang/*/info.json"))
    if not infos: print(name, "다시 띄우지 않음"); continue
    i = json.load(open(infos[0])); d = infos[0].rsplit("/", 1)[0]; gdb = open(f"{d}/gdb.txt", errors="replace").read()
    if i["silent_s"] > 10: bad.append(f"판정 {i['silent_s']} s")
    od = [tuple(map(float, x.split())) for x in open(f"{o}/fleet.jsonl.odom") if len(x.split()) == 2]
    last = [abs(v) for t, v in od if i["killed_at"] - 1 <= t <= i["killed_at"]]
    if not last or max(last) > 0.01: bad.append(f"끄기 전 1초 속도 {max(last, default=-1)}")
    before = max((abs(v) for t, v in od if i["found_at"] - i["silent_s"] - 2 <= t <= i["found_at"] - i["silent_s"]), default=-1)
    n = len(re.findall(r"^Thread \d+ ", gdb, re.M)); 
    if n != i.get("threads"): bad.append(f"스레드 {n}/{i.get('threads')}")
    frames = [f for f in ("unregister_timer", "removeWriterProxyData", "announceParticipantState", "check_remote_participant_liveliness", "assert_remote_participant_liveliness") if f in gdb]
    if "unregister_timer" not in frames or not {"announceParticipantState", "check_remote_participant_liveliness"} & set(frames): bad.append(f"교착 자리 {frames}")
    nav, fl, w, fsm = open(f"{o}/pids.txt").read().split(); after = open(f"{o}/fsm_after.txt").read().strip()
    if len(open(f"{o}/alive.txt").readlines()) != 3: bad.append("다른 프로세스가 바뀜")
    if not after or after == fsm: bad.append("pode_fsm이 다시 뜨지 않음")
    boots = [e for e in ev if e["ev"] == "boot"]; back = next((e["t"] for e in boots if e["t"] > i["killed_at"]), None)
    goal = next((e["t"] for e in ev if e["ev"] == "goal_end" and e["ok"] and back and e["t"] > back), None)
    note = any(e["ev"] == "detail" and e["v"].startswith("FSM_RESTARTED") for e in ev)
    if goal is None: bad.append("다음 목표를 못 끝냄")
    if not note: bad.append("관제가 글을 못 받음")
    if len(infos) != 1: bad.append(f"다시 띄우기 {len(infos)}번")
    ok_all += not bad
    print(name, "통과" if not bad else "미달: " + ", ".join(bad), f"| 멈추기 직전 속도 {before:.2f} 판정 {i['silent_s']} s, 정지 확인 +{i['stopped_at']-i['found_at']:.1f} s, 끔 +{i['killed_at']-i['found_at']:.1f} s, 관제에 다시 보임 +{(back or 0)-i['killed_at']:.1f} s, 다음 목표 완료 +{(goal or 0)-i['killed_at']:.1f} s, 스레드 {n}, 자리 {frames}")
print(f"통과 {ok_all}/{len(sys.argv)-2}")
