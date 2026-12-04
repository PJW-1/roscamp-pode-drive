"""버린 V8b 판의 사실 · 사건 덤프(주 세션 손 확인). 판정 도구는 바꾸지 않는다."""
import sys, json
from pathlib import Path
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w5-tt75gz/results/2026-12-05/cleaner_static_v2_gz/scripts")
import analyze as A
_bo = A.scenes.board_of
A.scenes.board_of = lambda n: _bo(n.split('.discard_')[0])
cap = {}
_f = A.facts_of
def facts_of(run, truth, odom, watch, states, events, mover, pairs, bag_end=None):
    cap.update(truth=truth, odom=odom, watch=watch, states=states, events=events, mover=mover)
    return _f(run, truth, odom, watch, states, events, mover, pairs, bag_end)
A.facts_of = facts_of
for d in sys.argv[1:]:
    cap.clear()
    f = A.load(Path(d))
    print("=====", Path(d).name)
    for k, v in f.items():
        s = json.dumps(v, default=str)
        print(f"  {k}: {s[:160]}")
    print("  -- mover:")
    for r in cap["mover"][:8]: print("   ", json.dumps(r)[:160])
    print("  -- states (changes):")
    last = None
    for t, s in cap["states"]:
        if s != last: print(f"    {t:8.2f} {s}"); last = s
    print("  -- events (pode3):")
    for t, c, src, det in cap["events"]:
        if src == "pode3" or c.startswith("CLEAN"): print(f"    {t:8.2f} {c} {det[:110]}")
    print("  -- watch changes:")
    last = None
    for t, ob, su, np_ in cap["watch"]:
        k = (ob, su, np_)
        if k != last: print(f"    {t:8.2f} obstacle={ob} suspect={su} no_progress={np_}"); last = k
    tr = cap["truth"].get("pode3", [])
    print("  -- truth every 60 s:")
    nxt = 0
    for t, x, y, yaw in tr:
        if t >= nxt: print(f"    {t:8.2f} {x:.3f} {y:.3f} {yaw:.2f}"); nxt = t + 60
