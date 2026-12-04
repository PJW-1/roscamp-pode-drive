"""버린 V8b 판: 참 자세가 edge 1 끝점 0.05 m 안에 든 시각들(edge 1을 보낸 때와 견줌)."""
import sys, math
from pathlib import Path
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w5-tt75gz/results/2026-12-05/cleaner_static_v2_gz/scripts")
import analyze as A
from fleet_core import coverage
_bo = A.scenes.board_of
A.scenes.board_of = lambda n: _bo(n.split('.discard_')[0])
cap = {}
_f = A.facts_of
def facts_of(run, truth, odom, watch, states, events, mover, pairs, bag_end=None):
    cap.update(truth=truth, events=events)
    return _f(run, truth, odom, watch, states, events, mover, pairs, bag_end)
A.facts_of = facts_of
end = coverage.make_plan(A.site()).edges[1][-1]
for d in sys.argv[1:]:
    cap.clear(); A.load(Path(d))
    sent = [t for t, c, s, det in cap["events"] if c == "CLEAN_SENT" and det.startswith("edge 1")]
    near = [(round(t, 2), round(math.hypot(x - end[0], y - end[1]), 3)) for t, x, y, _ in cap["truth"]["pode3"]
            if math.hypot(x - end[0], y - end[1]) <= A.ARRIVE_M]
    print(Path(d).name, "edge1 sent", sent, "ARRIVE_M", A.ARRIVE_M, "near n", len(near), "first", near[:1], "last", near[-1:])
