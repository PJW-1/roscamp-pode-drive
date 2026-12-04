"""out/cmd_ramp.txt에서 start 넘겨받음의 순번 2~4 가운데 25 ms 넘은 호출이 낸 명령 v가 앞 호출의 v 이상인지 센다.
(Optimizer::fallback이 그 호출 안에서 reset했다면 제어열이 0에서 다시 출발하므로 v가 첫 호출과 비슷한 크기일 것이라는 추론에 쓴다.
 잡음을 새로 뽑으므로 보장은 아니다. README 2.2절 (c).)
  python3 ramp_check.py > ../out/ramp_check.txt
"""
import re
from pathlib import Path

blocks = (Path(__file__).resolve().parent.parent / "out" / "cmd_ramp.txt").read_text(encoding="utf-8").split("== ")[1:]
heavy = cont = 0
bad, base = [], []
for b in blocks:
    lines = b.strip().splitlines()
    rows = []
    for ln in lines[1:]:
        m = re.search(r"#(\d+) [\d.]+\s+([\d.]+) ms \| cmd v ([\d.-]+) w", ln)
        if m:
            rows.append((int(m.group(1)), float(m.group(2)), float(m.group(3))))
    for (k, ms, v), (_, _, v0) in zip(rows[1:4], rows[0:3]):
        if ms > 25:
            heavy += 1
            if v >= v0 - 0.002:
                cont += 1
            else:
                bad.append((lines[0], k, ms, v0, v))
    base.append((lines[0], [r[2] for r in rows[:4]], [r[1] for r in rows[:4]]))
print(f"start 넘겨받음 {len(blocks)} | 순번 2~4의 25 ms 넘은 호출 {heavy} | 그 호출의 명령 v가 앞 호출 이상 {cont} | 아닌 것 {bad}")
for h, v, ms in base:
    print(f"  {h} | 명령 v {v} | compute_ms {ms}")
