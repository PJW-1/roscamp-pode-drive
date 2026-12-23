"""관제 기록 감시(읽기만): 경고 · 오류는 모두, 진행은 큰 것만 한 줄씩. watch_fleet.py <기록.jsonl>"""
import json, os, subprocess, sys, time

path = sys.argv[1]
KEEP = {"ORDER_BOUND", "DOCK_FRONT", "DOCKED", "CLEAN_LAP_START", "CLEAN_LAP_DONE", "CLEAN_LAPS_END", "CLEAN_YIELD",
        "CLEAN_AT_HOME", "ROBOT_REINSTATED", "LOCALIZED", "BLOCKED_WAIT", "ARM_STATE_BACK", "ARM_RESTARTED",
        "DOCK_QUEUED", "ZONES_CLEARED"}
states, last, dead, idle = {}, {}, False, 0.0
def say(t, s): print(time.strftime("%T", time.localtime(t)), s, flush=True)
f = open(path, encoding="utf-8"); buf = ""
while True:
    chunk = f.readline()
    if not chunk:
        if time.time() - idle > 5:
            idle = time.time()
            up = subprocess.run(["pgrep", "-f", "fleet_manager_node"], capture_output=True).returncode == 0
            if up == dead: dead = not up; say(time.time(), "관제가 다시 떴다" if up else "관제 프로세스가 없다")
            if up and time.time() - os.path.getmtime(path) > 10: say(time.time(), "관제 기록이 10초 넘게 멈춤")
        time.sleep(0.3); continue
    buf += chunk
    if not buf.endswith("\n"): continue
    line, buf = buf, ""
    try: x = json.loads(line)
    except ValueError: continue
    t = x.get("t", 0)
    if x.get("in") == "on_robot_state":
        a = x["args"]; r, s = a[0], a[4]
        if s != states.get(r):
            if s in ("ERROR", "LOCALIZING", "BLOCKED", "ESTOP") or states.get(r) in ("ERROR", "LOCALIZING", "BLOCKED", "ESTOP"):
                say(t, f"{r} {states.get(r)} → {s} ({a[1]:.2f}, {a[2]:.2f}) {json.dumps(a[6:9], ensure_ascii=False)[:120]}")
            states[r] = s
    elif x.get("in") in ("on_dock_result", "on_swap_result", "on_fill_result", "on_estop"):
        say(t, f"{x['in']} {json.dumps(x['args'], ensure_ascii=False)[:200]}")
    elif x.get("out") == "EventOut" and (x["level"] != "INFO" or x["code"] in KEEP):
        k = (x["robot"], x["code"], x["detail"][:40])
        if t - last.get(k, 0) < 30: continue
        last[k] = t; say(t, f"{x['level']} {x['robot']} {x['code']}: {x['detail'][:170]}")
