"""Replay fleet_record.jsonl through the release core and log why the cleaner's home leg was refused."""
import sys, json, math
repo, rec = sys.argv[1], sys.argv[2]
t0 = float(sys.argv[3]) if len(sys.argv) > 3 else None
sys.path.insert(0, repo + "/tools"); sys.path.insert(0, repo + "/pc/fleet_core")
import replay as R
from fleet_core.traffic.zone import cleaning as C
orig_admit = C.Cleaning._clean_admit
orig_stuck = C.Cleaning._clean_note_stuck
last = {}
def fmt(self):
    out = []
    for o in self._robots.values():
        out.append(f"{o.name}@({o.x:.3f},{o.y:.3f}) holds{list(self.grants.nodes_of(o.name))} "
                   f"goal={getattr(o.goal,'end',None)} route={'Y' if o.route is not None else 'N'}")
    return "; ".join(out) + f" | waiting={dict(self.grants.waiting())}"
def admit(self, m, leg, leaving=""):
    res = orig_admit(self, m, leg, leaving)
    job = self._cleaners.get(m.name)
    if job is not None and job.homing:
        now = self._clock()
        key = (res[1], leg.target, leaving)
        if last.get("k") != key or now - last.get("t", 0) > 5:
            last.update(k=key, t=now)
            pts = [(round(x, 3), round(y, 3)) for x, y in leg.points]
            rel = now - t0 if t0 else now
            print(f"[admit t={rel:.2f}] kind={leg.kind} target={leg.target} leaving={leaving!r} "
                  f"why={res[1]!r} nodes={list(leg.nodes)} pts={pts}\n    {fmt(self)}")
    return res
def stuck(self, m, job, now):
    was = job.stuck_noted
    orig_stuck(self, m, job, now)
    if job.stuck_noted and not was:
        rel = now - t0 if t0 else now
        print(f"[STUCK t={rel:.2f}] since={job.stuck_since - (t0 or 0):.2f} {fmt(self)}")
C.Cleaning._clean_admit = admit
C.Cleaning._clean_note_stuck = stuck
r = R.replay(rec)
print("replay same:", r.same, "line", r.line, "inputs", r.inputs, "uncompared", r.uncompared)
if not r.same:
    print(" rec:", r.recorded[:300]); print(" got:", r.produced[:300])
