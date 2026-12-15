#!/usr/bin/env python3
"""py-spy raw(접은 스택) 파일에서 시간 많이 쓰는 함수를 센다.
    python3 pyspy_top.py <pyspy_X.txt> [--top 5] [--seconds 30] [--rate 100]
- 자기 시간(self): 스택 맨 끝(잎) 함수의 표본 수.
- 포함 시간(total): 그 함수가 스택 어디든 든 표본 수(한 표본에 한 번만).
- py-spy는 쉬는(idle) 스레드 표본을 기본으로 빼므로, 표본은 파이썬이 실제로 돌던 때다.
  활성 비율 = 표본 수 / (초 × 표본 주기)이며, 스레드가 여럿이면 100 %를 넘을 수 있다.
"""
import argparse
import re
from collections import Counter

LINE = re.compile(r"^(?P<func>.*?) \((?P<file>[^()]*?)(?::(?P<line>\d+))?\)$")


def key(frame, lines=False):
    m = LINE.match(frame.strip())
    if not m:
        return frame.strip()
    short = "/".join(m.group("file").split("/")[-2:])
    ln = f":{m.group('line')}" if lines and m.group("line") else ""
    return f"{m.group('func')} ({short}{ln})"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("raw")
    ap.add_argument("--top", type=int, default=5)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--rate", type=float, default=100.0)
    ap.add_argument("--lines", action="store_true", help="자기 시간을 줄 번호까지 가른다")
    a = ap.parse_args()
    self_c, total_c, n = Counter(), Counter(), 0
    for line in open(a.raw, encoding="utf-8", errors="replace"):
        line = line.rstrip("\n")
        stack, _, count = line.rpartition(" ")
        if not stack or not count.isdigit():
            continue
        c = int(count)
        raw = [f for f in stack.split(";") if f]
        frames = [key(f) for f in raw]
        if not frames:
            continue
        n += c
        self_c[key(raw[-1], a.lines)] += c
        for f in set(frames):
            total_c[f] += c
    print(f"표본 {n} (활성 비율 {100 * n / (a.seconds * a.rate):.1f} %)")
    print("자기 시간 상위:")
    for f, c in self_c.most_common(a.top):
        print(f"  {100 * c / n:5.1f} %  {f}")
    print("포함 시간 상위(스레드 시작 · spin 같은 바깥 틀은 뺌):")
    outer = ("_bootstrap", "run (threading.py)", "<module>", "main (", "spin (", "spin_once")
    shown = 0
    for f, c in total_c.most_common():
        if any(o in f for o in outer):
            continue
        print(f"  {100 * c / n:5.1f} %  {f}")
        shown += 1
        if shown >= a.top:
            break


if __name__ == "__main__":
    main()
