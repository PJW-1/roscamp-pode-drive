#!/usr/bin/env python3
"""1 cm 지도에서 1 m 직진과 제자리 회전을 할 자리를 찾는다(벽 면까지 가장 넓은 자리).

    python3 find_spot.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/real_pode/loc_score"))
import numpy as np  # noqa: E402
import truth as tr  # noqa: E402

BODY, SPIN, LENGTH = 0.085, 0.12, 1.0  # 몸 반지름, 돌 때 반지름, 직진 거리(m)


def main():
    field = tr.Field()
    free = lambda x, y: field.at(np.asarray(x, float), np.asarray(y, float))[0]  # noqa: E731
    step = np.linspace(0, LENGTH, 101)
    rows = []
    for x in np.arange(0.10, 1.90, 0.05):
        for y in np.arange(0.10, 0.90, 0.01):
            for deg in (0, 90, 180, 270):
                c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
                way = free(x + c * step, y + s * step)
                end = free([x + c * LENGTH], [y + s * LENGTH])[0]
                if way.min() > BODY and end > SPIN:
                    rows.append((way.min() - BODY, end - SPIN, x, y, deg))
    rows.sort(key=lambda r: (-round(min(r[0], r[1] + SPIN - BODY), 2), -r[1]))
    print("| 놓는 자리 x, y, 방향 | 직진 길 옆 틈(몸에서) | 끝 자리에서 돌 때 틈 |\n|---|---|---|")
    for side, spin, x, y, deg in rows[:8]:
        print(f"| ({x:.2f}, {y:.2f}, {deg}도) | {100 * side:.1f} cm | {100 * spin:.1f} cm |")
    print("\n| 자리 | 벽까지 | 돌 때 틈 |\n|---|---|---|")
    for name, x, y in (("P-3", 0.64, 0.103), ("E-3", 0.64, 0.24), ("직진 시작", 0.45, 0.58), ("직진 끝", 1.45, 0.58)):
        d = free([x], [y])[0]
        print(f"| {name} ({x:.2f}, {y:.3f}) | {100 * d:.1f} cm | {100 * (d - SPIN):+.1f} cm |")


if __name__ == "__main__":
    main()
