"""G7 진단 판 확인(기준 docs/people_stop_hold_criteria_2026-12-05.md 1절, 주 세션).
실패 꼴 판: 사람이 통로 가운데(y 0.58 +- 0.005)에 서 있는 동안 wait_end가 난 판.
실패 꼴마다 (가) 그 기다림의 wait_start부터 wait_end까지 plan_seq가 올랐는가, (나) wait_end 바로 앞 진단 줄의 hit가 거짓인가.
사용: python3 g7_diag.py <legs 폴더> [장면(기본 p_long)]"""
import json
import math
import sys
from bisect import bisect_left
from pathlib import Path

legs = Path(sys.argv[1])
scene = sys.argv[2] if len(sys.argv) > 2 else "p_long"
STAND_Y, TOL = 0.58, 0.005


def at(track, t):
    ts = [r[0] for r in track]
    k = min(bisect_left(ts, t), len(track) - 1)
    return track[k]


fails, ok_ab, other, nodiag = [], [], [], []
for f in sorted(legs.glob(f"{scene}_*.json")):
    rec = json.loads(f.read_text(encoding="utf-8"))
    diag = [(t, d) for t, d in rec.get("people_diag", []) if isinstance(d, dict)]
    if not diag:
        nodiag.append(f.name)
        print(f"{f.name}: people_diag 없음")
        continue
    movers, truth = rec["movers"], rec["truth"]
    start = None
    ends = []
    for k, (t, d) in enumerate(diag):
        if d.get("event") == "wait_start":
            start = (t, d)
        elif d.get("event") == "wait_end":
            m = at(movers, t)[1]
            standing = abs(m[1] - STAND_Y) <= TOL
            prev = diag[k - 1][1] if k > 0 else None
            ends.append((t, d, start, standing, prev, m))
            start = None
    waits = sum(1 for _, d in diag if d.get("event") == "wait_start")
    bad = [e for e in ends if e[3]]
    print(f"{f.name}: wait_start {waits}, wait_end {len(ends)}, 사람이 서 있는 동안 wait_end {len(bad)}")
    for t, d, st, standing, prev, m in bad:
        a = st is not None and d.get("plan_seq", -1) > st[1].get("plan_seq", -1)
        b = prev is not None and prev.get("hit") is False
        r = at(truth, t)
        dist = math.hypot(m[0] - r[1], m[1] - r[2])
        print(f"  wait_end t={t:.2f} 기다림 시작 t={st[0]:.2f} " if st else f"  wait_end t={t:.2f} 기다림 시작 없음 ",
              f"plan_seq {st[1].get('plan_seq') if st else None} -> {d.get('plan_seq')} (가)={a} | "
              f"앞 줄 hit={prev.get('hit') if prev else None} pts={prev.get('pts') if prev else None} "
              f"band={prev.get('band') if prev else None} (나)={b} | 사람-로봇 중심 {dist:.3f} m, "
              f"end_reason={d.get('end_reason')}")
        (ok_ab if a and b else other).append(f"{f.name}@{t:.1f}")
    if bad:
        fails.append(f.name)
print(f"판 {len(list(legs.glob(f'{scene}_*.json')))}, 진단 없음 {len(nodiag)}, 실패 꼴 판 {len(fails)}: {fails}")
print(f"(가)(나) 채움 {len(ok_ab)}: {ok_ab}")
print(f"채우지 않음 {len(other)}: {other}")
if not fails:
    print("판정: 이번 판에서는 재현 안 됨")
elif not other:
    print("판정: 확인됨")
else:
    print("판정: 다른 까닭이 섞임")
