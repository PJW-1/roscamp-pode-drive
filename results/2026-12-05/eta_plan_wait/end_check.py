"""leg_left 끝 보정(nav_pass_m)을 12-02 Gazebo 기록 표본에 얹어 본다(참고, 판정 아님).

    python3 end_check.py [--pass-m 0.12]

표본은 results/2026-12-02/eta_from_plan/gz_samples.json.gz의 leg_left 표본(재생으로 얻은 것)이다.
표본에는 그때 다음 조각을 이미 받았는지가 없다. 그래서 같은 주문에 뒤 seq 표본이 있는 nav_goal 조각을
"다음 조각 있음"(넘어감), 없는 조각을 "끝 조각"(서서 끝냄)으로 나눈다. 이 나눔은 추측이다.
넘어감 묶음에만 경로 거리에서 nav_pass_m을 뺀다(leg_left.done_m과 같은 보정). 실제는 표본 시각부터
SEGMENT_DONE까지 참 자세로 달린 거리(driven_m, 끝 점으로 맞추지 않은 값)다.
"""
from __future__ import annotations

import argparse
import gzip
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1] / "2026-12-02" / "eta_from_plan"
sys.path.insert(0, str(SRC))
from eta_err import stats  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pass-m", type=float, default=0.12)
    args = ap.parse_args()
    data = json.load(gzip.open(SRC / "gz_samples.json.gz"))
    samples = [s for s in data["leg_left"] if s["mode"] == "nav_goal" and s.get("path_m")]
    seqs = {}
    for s in data["leg_left"]:
        seqs.setdefault((s["run"], s["order_id"]), set()).add(s["seq"])
    rows = []
    for name, has_next in (("다음 조각 있음(넘어감으로 봄)", True), ("끝 조각(서서 끝냄으로 봄)", False)):
        chosen = [s for s in samples
                  if (max(seqs[(s["run"], s["order_id"])]) > s["seq"]) == has_next]
        for label, pass_m in (("경로", 0.0), ("경로 - nav_pass_m", args.pass_m if has_next else 0.0),
                              ("곧은 선", None)):
            if label == "곧은 선":
                errors = [s["straight_m"] - s["driven_m"] for s in chosen]
            else:
                errors = [max(0.0, s["path_m"] - pass_m) - s["driven_m"] for s in chosen]
            st = stats(errors)
            if st:
                legs = len({(s["run"], s["robot"], s["order_id"], s["seq"]) for s in chosen})
                rows.append((name, legs, label, st))
    print("| 묶음 | 조각 수 | 예측 | 표본 수 | 평균 오차 m | 평균 절대 오차 m | 90% 절대 오차 m |")
    print("|---|---|---|---|---|---|---|")
    for name, legs, label, st in rows:
        print(f"| {name} | {legs} | {label} | {st['n']} | {st['bias']:+.3f} | {st['mae']:.3f} "
              f"| {st['p90']:.3f} |")


if __name__ == "__main__":
    main()
