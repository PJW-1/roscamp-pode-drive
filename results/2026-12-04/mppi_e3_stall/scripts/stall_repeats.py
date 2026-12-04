"""칸 구간 csv(tune_legs · settle_legs · noshim_legs)에서 10 s 넘는 멈춤 구간을 판 번호와 함께 모은다(기록용).
  python3 stall_repeats.py <이름>=<csv> ...
- 멈춤 = stall_far_s > 10(분석 도구의 "목표 밖 10 s 멈춤"). MPPI 구간만 본다.
- 같은 controller · 구간 · 판 번호가 여러 칸에서 서는지 본다(판 번호가 같으면 칸 안 순서가 같다).
"""
from __future__ import annotations

import csv
import sys
from collections import defaultdict


def rows(label, path):
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if "MPPI" not in r["controller"]:
                continue
            yield label, r


def main():
    stalls, legs = [], defaultdict(int)
    for arg in sys.argv[1:]:
        label, path = arg.split("=", 1)
        for lab, r in rows(label, path):
            legs[(lab, r["controller"])] += 1
            s = float(r.get("stall_far_s") or 0)
            if s > 10.0:
                stalls.append((lab, r["scenario"], r["leg"], r["controller"], int(r["repeat"]), round(s, 2),
                               r["status"], round(float(r["end_err_m"] or "nan"), 3),
                               round(float(r["body_min_m"] or "nan"), 3), r["blocked"]))
    print("칸\t장면\t구간\tcontroller\t판\tstall_far_s\t끝 상태\tend_err_m\tbody_min_m\tblocked")
    for s in stalls:
        print("\t".join(map(str, s)))
    print()
    print("칸 · controller별 구간 수와 멈춤 수")
    for (lab, ctl), n in sorted(legs.items()):
        k = sum(1 for s in stalls if s[0] == lab and s[3] == ctl)
        print(f"{lab}\t{ctl}\t{n}\t{k}")
    print()
    print("같은 (controller, 구간, 판)이 선 칸")
    by = defaultdict(list)
    for s in stalls:
        by[(s[3], s[2], s[4])].append(s[0])
    for k, v in sorted(by.items()):
        if len(v) > 1:
            print(k, v)


if __name__ == "__main__":
    main()
