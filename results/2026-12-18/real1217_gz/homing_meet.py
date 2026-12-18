#!/usr/bin/env python3
"""집으로 가는 동안 꺼진 만남 검사가 무엇을 말했을지: homing_meet.py <fleet_record.jsonl> [시작 s] [끝 s]
관제 입력을 ROS 없이 다시 넣고(tools/replay.py), 청소 로봇이 집으로 가는(homing) 차례마다 _clean_meeting을
따로 불러 그 답(만난 로봇과 까닭)을 찍는다. 관제의 판단에는 손대지 않는다(cleaning.py:1315는 homing이면
_clean_meeting을 부르지 않는다). 시각은 시뮬 시간."""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "tools"))
import replay as rp  # noqa: E402
from fleet_core.traffic.zone.cleaning import Cleaning  # noqa: E402

path = sys.argv[1]
t0 = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
t1 = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
now, said, last = [0.0], [], {}
plain = Cleaning._clean_step


def step(self, m):
    job = self._cleaners[m.name]
    if job.homing and t0 <= now[0] <= t1:
        other, why = self._clean_meeting(m, job)  # gaps_seen만 바뀐다. homing 동안 다른 곳은 쓰지 않는다
        near = {o.name: math.dist((m.x, m.y), (o.x, o.y)) for o in self._robots.values() if o is not m}
        key = (other.name if other else "", why.split("(")[0])
        if last.get(m.name) != key:
            said.append(f"{now[0]:.2f} s {m.name} homing, escape_from={job.escape_from or '-'}: "
                        f"{why or '만남 없음'} | 중심 거리 " + ", ".join(f"{k} {v:.3f}" for k, v in near.items()))
            last[m.name] = key
    return plain(self, m)


Cleaning._clean_step = step
lines, (head, *rest), _ = rp._read(path)
core = rp.start_core(head, lambda: now[0])
for entry in rest:
    if "in" not in entry:
        continue
    if entry["t"] > t1:
        break
    now[0] = entry["t"]
    getattr(core, entry["in"])(*rp._arguments(entry))
print("\n".join(said) or "그 사이에 homing 차례가 없음")
recorded = [e for e in rest if e.get("out") == "EventOut" and e.get("robot") == "pode3" and t0 <= e["t"] <= t1
            and e["code"] in ("CLEAN_HOME", "CLEAN_AT_HOME", "CLEAN_YIELD")]
print("기록의 청소 로봇 사건:", "; ".join(f"{e['t']:.2f} {e['code']} {e['detail'][:60]}" for e in recorded))
