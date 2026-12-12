"""Replay with tuck.turn_gap disabled (pre-265698777 behaviour) and report whether any output differs."""
import sys, math
repo, rec = sys.argv[1], sys.argv[2]
sys.path.insert(0, repo + "/tools"); sys.path.insert(0, repo + "/pc/fleet_core")
import replay as R
from fleet_core import tuck
calls = [0]
def off(*a, **k):
    calls[0] += 1
    return math.inf
if sys.argv[3] == "off":
    tuck.turn_gap = off
else:
    real = tuck.turn_gap
    def on(*a, **k):
        calls[0] += 1
        return real(*a, **k)
    tuck.turn_gap = on
r = R.replay(rec)
print(sys.argv[3], "turn_gap calls", calls[0], "same:", r.same, "line", r.line)
if not r.same:
    print(" rec:", r.recorded[:400]); print(" got:", r.produced[:400])
