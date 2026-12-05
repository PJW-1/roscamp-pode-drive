"""TT-73 판정 전 손 확인(기준 docs/people_stop_criteria_2026-12-05.md 5절 끝, 주 세션).
① 켬 판: [t_start, t_end] 안 people_wait 표본 수 >= (t_end - t_start) * 2
② 사람 장면(movers_names에 p_로 시작하는 이름): [t_start, t_end] 안 mover 자세 표본이 1개 이상
걸린 판은 no_data에 더한다. 사용: python3 tt73_handcheck.py <legs 폴더> <on|off>
"""
import json
import sys
from pathlib import Path

legs, mode = Path(sys.argv[1]), sys.argv[2]
rows, bad = [], []
for f in sorted(legs.glob("*.json")):
    rec = json.loads(f.read_text(encoding="utf-8"))
    t0, t1 = rec["t_start"], rec["t_end"]
    pw = [r for r in rec.get("people_wait", []) if t0 <= r[0] <= t1]
    need = (t1 - t0) * 2
    names = rec.get("movers_names", [])
    person = any(n.startswith("p_") for n in names)
    mv = [r for r in rec.get("movers", []) if t0 <= r[0] <= t1]
    c1 = (len(pw) >= need) if mode == "on" else None
    c2 = (len(mv) >= 1) if person else None
    rows.append((f.name, rec.get("scenario"), rec.get("repeat"), round(t1 - t0, 1), len(pw), round(need, 1),
                 c1, person, len(mv), c2))
    if c1 is False or c2 is False:
        bad.append(f.name)
print("file scenario repeat dur_s people_wait_n need check1 person mover_n check2")
for r in rows:
    print(*r)
print(f"legs {len(rows)}  failed {len(bad)}: {bad}")
