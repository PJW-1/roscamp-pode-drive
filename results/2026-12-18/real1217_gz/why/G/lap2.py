#!/usr/bin/env python3
"""run1(및 다른 판) 2바퀴째 시작 때 줄마다 넘긴 까닭을 다시 넣기로 찍는다.
lap2.py <repo> <fleet_record.jsonl> <t_from> <t_to>
- 감싼 함수: Cleaning._clean_conflict, _parked_blocker, _clean_trim, _clean_skip (값만 찍고 결과는 그대로)
- 청소 로봇 · 운반 로봇의 자세/단계를 입력마다(창 안) 적는다."""
import math
import sys
from pathlib import Path

REPO = Path(sys.argv[1])
sys.path.insert(0, str(REPO / "tools"))
import replay as rp  # noqa: E402
from fleet_core.traffic.zone.cleaning import Cleaning, _path_gap  # noqa: E402

path, t0, t1 = sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
now = [0.0]
log = []


def inwin():
    return t0 <= now[0] <= t1


def wrap(name):
    orig = getattr(Cleaning, name)

    def f(self, *a, **k):
        r = orig(self, *a, **k)
        if inwin():
            if name == "_clean_conflict":
                m, leg = a[0], a[1]
                pts = leg.points
                extra = []
                for o in self._robots.values():
                    if o is m or not o.placed:
                        continue
                    extra.append(f"{o.name}@({o.x:.3f},{o.y:.3f}) gap_leg={_path_gap((o.x, o.y), pts):.3f} "
                                 f"gap_leg0={math.dist((o.x, o.y), pts[0]):.3f} "
                                 f"gap_rest={_path_gap((o.x, o.y), pts[1:]) if len(pts) > 1 else float('nan'):.3f}")
                log.append(f"{now[0]:.2f} conflict leg={leg.target}:{leg.line} p0=({pts[0][0]:.3f},{pts[0][1]:.3f}) "
                           f"p1={tuple(round(v,3) for v in pts[1]) if len(pts)>1 else None} n={len(pts)} nodes={list(leg.nodes)} "
                           f"ahead={'y' if len(a) > 3 and a[3] is not None or k.get('ahead') is not None else 'n'} "
                           f"-> {r!r} | " + " ; ".join(extra))
                if r.endswith("stands near") and len(pts) > 1:
                    # 가정 검사(결과에는 쓰지 않음): 다리의 첫 점(청소 로봇 자기 자리)을 뺐다면 무엇이 나왔나
                    import dataclasses
                    alt = orig(self, m, dataclasses.replace(leg, points=tuple(pts[1:])), *a[2:], **k)
                    log.append(f"{now[0]:.2f}   without_first_point -> {alt!r}")
            elif name == "_clean_trim":
                log.append(f"{now[0]:.2f} trim k={a[2]} parked={a[3]} -> {r}")
            elif name == "_clean_skip":
                log.append(f"{now[0]:.2f} SKIP k={a[2]} why={a[3]}")
            elif name == "_parked_blocker":
                log.append(f"{now[0]:.2f} parked_blocker({a[0]!r}) -> {r!r}")
        return r
    setattr(Cleaning, name, f)


for n in ("_clean_conflict", "_clean_trim", "_clean_skip", "_parked_blocker"):
    wrap(n)

lines, (head, *rest), _ = rp._read(path)
core = rp.start_core(head, lambda: now[0])
core.record_to(lambda line: None)
tr = core.traffic
last = {}
for entry in rest:
    if "in" not in entry:
        if entry.get("out") == "EventOut" and inwin() and entry.get("robot") in tr._cleaners:
            log.append(f"{entry['t']:.2f} [rec] {entry['code']} {entry['detail'][:140]}")
        continue
    now[0] = entry["t"]
    getattr(core, entry["in"])(*rp._arguments(entry))
    if inwin():
        for o in tr._robots.values():
            job = tr._cleaners.get(o.name)
            st = (o.phase, o.node, round(o.x, 2), round(o.y, 2),
                  (job.stage, job.lap, job.homing, job.escape_from, len(job.queue)) if job else
                  (tr._idle_parked(o), o.goal is not None, o.dispatch is not None))
            if last.get(o.name) != st:
                last[o.name] = st
                log.append(f"{now[0]:.2f} STATE {o.name} {st} pose=({o.x:.3f},{o.y:.3f})")
print("\n".join(log))
