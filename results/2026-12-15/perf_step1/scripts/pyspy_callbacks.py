#!/usr/bin/env python3
"""py-spy raw에서 표본을 '우리 콜백(노드 파일의 첫 함수)'과 '실행기 일(대기 목록 만들기 등)'로 나눈다.
    python3 pyspy_callbacks.py <pyspy2_X.txt> <노드 파일 글자(예: pode_fsm/node.py)>
"""
import re
import sys
from collections import Counter

FR = re.compile(r"^(?P<f>.*?) \((?P<p>[^()]*?)(?::\d+)?\)$")
SKIP = {"main", "<module>", "_spin", "spin"}


def main():
    raw, user = sys.argv[1], sys.argv[2]
    c, n = Counter(), 0
    for line in open(raw, encoding="utf-8", errors="replace"):
        stack, _, k = line.rstrip("\n").rpartition(" ")
        if not stack or not k.isdigit():
            continue
        k = int(k)
        n += k
        name = None
        for f in stack.split(";"):
            m = FR.match(f.strip())
            if m and user in m["p"] and m["f"].split(".")[-1] not in SKIP:
                name = m["f"]
                break
        if name is None:
            name = "(실행기: 대기 목록 만들기 · 깨어남 처리)" if "wait_for_ready" in stack else "(실행기: 그 밖)"
        c[name] += k
    print(f"표본 {n}")
    for f, k in c.most_common(8):
        print(f"  {100 * k / n:5.1f} %  {f}")


if __name__ == "__main__":
    main()
