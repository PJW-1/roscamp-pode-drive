"""버린 V8b 판: 원기둥에 닿은 뒤 참 속도 · odom 속도 · 감시 값 시각열(주 세션 손 확인)."""
import sys, json
from pathlib import Path
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w5-tt75gz/results/2026-12-05/cleaner_static_v2_gz/scripts")
import analyze as A
_bo = A.scenes.board_of
A.scenes.board_of = lambda n: _bo(n.split('.discard_')[0])
cap = {}
_f = A.facts_of
def facts_of(run, truth, odom, watch, states, events, mover, pairs, bag_end=None):
    cap.update(truth=truth, odom=odom, watch=watch, events=events, mover=mover)
    return _f(run, truth, odom, watch, states, events, mover, pairs, bag_end)
A.facts_of = facts_of
for d in sys.argv[1:]:
    cap.clear()
    f = A.load(Path(d))
    sp = A.speeds(cap["truth"]["pode3"])
    placed = f["object"]["placed"]
    if placed is None:  # 놓기 응답이 ok:false였던 판: 첫 place 시도 시각으로 대신한다(손 확인 표시)
        tries = [r["t"] for r in cap.get("mover", []) if r.get("ev") == "place"]
        placed = tries[0] if tries else 0.0
        print("  placed unknown (place ok:false); using first place attempt", placed)
    spans = A.still_spans(sp, placed)
    print("=====", Path(d).name, "contact", f["contact"], "obj_gap", (None if f["object_min_gap"] is None else round(f["object_min_gap"], 4)),
          "suspect_first", f["suspect_first"], "no_progress", f["no_progress"], "clean_no_progress", f["clean_no_progress"],
          "sent_after_np", f["sent_after_no_progress"], "edges_done", f["edges_done"], "edge1_end_reached", f["edge1_end_reached"])
    np_ev = A.first(cap["events"], "CLEAN_NO_PROGRESS")
    print("  CLEAN_NO_PROGRESS at", np_ev)
    if not spans: print("  no still span"); continue
    s0 = spans[0][0] if len(spans) == 1 else max(spans, key=lambda s: s[1] - s[0])[0]
    print("  longest still span start", round(s0, 3), "spans", [(round(a, 2), round(b, 2)) for a, b in spans])
    lo, hi = s0 - 1.0, s0 + 3.0
    print("  truth speed (t, v) in window:")
    print("   ", [(round(t, 2), round(v, 3)) for t, v in sp if lo <= t <= hi][::5])
    print("  odom (t, v) in window:")
    print("   ", [(round(t, 2), round(v, 3)) for t, v in sorted(cap["odom"]) if lo <= t <= hi][::3])
    # 1 s 창 가운데 odom이 0.03 이상으로 이어진 가장 긴 시간
    od = [(t, v) for t, v in sorted(cap["odom"]) if s0 <= t <= s0 + 5]
    best, cur, st = 0.0, None, None
    for t, v in od:
        if v >= A.STUCK_ODOM_V:
            st = t if st is None else st
            best = max(best, t - st)
        else:
            st = None
    print("  longest odom>=0.03 run after still start: %.3f s" % best)
