#!/usr/bin/env python3
"""3단계 관제 기록을 ROS 없이 재생하고, 청소 로봇이 집으로 가지 못한 까닭(돌아가기 Nav2 다리의 거절 이유)을 찍는다.
    python3 replay_stuck.py <c-1214-pc 경로> <fleet_1214_s3.jsonl> [청소 로봇]"""
import sys

repo, rec = sys.argv[1], sys.argv[2]
who = sys.argv[3] if len(sys.argv) > 3 else "pode2"
sys.path[:0] = [f"{repo}/tools", f"{repo}/pc/fleet_core"]
import replay as R  # noqa: E402

_, entries, _ = R._read(rec)
head, *rest = entries
now = [0.0]
core = R.start_core(head, lambda: now[0])
for e in rest:
    if "in" in e:
        now[0] = e["t"]
        getattr(core, e["in"])(*R._arguments(e))
tr = next(v for v in vars(core).values() if hasattr(v, "_clean_plan"))
m, job = tr._robots[who], tr._cleaners[who]
print("마지막 입력 시각", now[0], "| 로봇", who, (round(m.x, 3), round(m.y, 3)), "phase", m.phase)
print("job", {k: getattr(job, k) for k in ("stage", "homing", "back_nav", "goal_id", "leg", "stuck_since")})
leg = tr._back_leg(m, job)
print("돌아가기 다리", leg.kind, leg.target, [tuple(round(c, 3) for c in p) for p in leg.points], leg.nodes)
print("거절 이유:", repr(tr._clean_conflict(m, leg, "")))
print("다음 다리:", tr._clean_next(m, job, now[0]))
