"""실물과 시뮬의 넘김 단위 비교 표(5.2 맞추기). bag은 읽지 않는다: handoff_classify.py의 넘김 csv와 ramp_compare.py의
회전 csv · 요약 json을 읽는다.
  python3 compare.py 이름=넘김.csv,회전.csv,요약.json,구간수 [이름=...] [--out 표.md]
- 주행 중 회전 = 넘김 csv에서 pre_age가 있고 1.0 s 이하인 줄(직전까지 주행 명령이 나가던 회전). 나머지는 구간 첫 회전.
- 긴 회전 = rot_dur 0.15 s 이상(한 주기짜리 회전과 나눈다).
- 멈춘 데서 시작 = 회전 csv의 |w_odom_start| < 0.1.
"""
import argparse
import csv
import json
import statistics
import sys
from pathlib import Path

LONG_S, START_AGE, REST_W = 0.15, 1.0, 0.1


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def q(vals, digits=2):
    v = sorted(x for x in vals if x is not None)
    if not v:
        return "-"
    g = lambda p: v[min(len(v) - 1, int(p * (len(v) - 1) + 0.5))]  # noqa: E731
    return f"{g(0.5):.{digits}f} ({g(0.25):.{digits}f}~{g(0.75):.{digits}f}, n {len(v)})"


def load(spec):
    name, _, rest = spec.partition("=")
    hand, ramp, summ, legs = rest.split(",")
    with open(hand, encoding="utf-8") as fh:
        h = list(csv.DictReader(fh))
    with open(ramp, encoding="utf-8") as fh:
        r = list(csv.DictReader(fh))
    return name, h, r, json.loads(Path(summ).read_text(encoding="utf-8")), int(legs)


def column(h, r, summ, legs):
    mid = [x for x in h if (a := num(x["pre_age"])) is not None and a <= START_AGE]
    lng = [x for x in mid if num(x["rot_dur"]) >= LONG_S]
    over = [x for x in lng if x["class"] == "overshoot"]
    rest = [x for x in r if (w := num(x["w_odom_start"])) is not None and abs(w) < REST_W]
    per = lambda k: "-" if summ.get(k, [None])[0] is None else f"{summ[k][0]:.3f} (p95 {summ[k][1]:.3f})"  # noqa: E731
    return {
        "구간 수 · 넘김 수": f"{legs} · {len(h)}",
        "넘길 때 \\|odom w\\| rad/s (모든 넘김)": q(abs(num(x["w_odom_h"])) for x in h),
        "넘길 때 \\|odom w\\| rad/s (주행 중 긴 회전)": q(abs(num(x["w_odom_h"])) for x in lng),
        "회전 가속 rad/s² (odom w 0.1→0.5)": q(num(x["acc_odom"]) for x in r),
        "0.5 rad/s까지 오르는 시간 s (멈춘 데서 시작)": q(num(x["rise05_odom"]) for x in rest),
        "명령 − odom w rad/s (0.1→0.5 동안)": q((num(x["gap_cmd_odom"]) for x in r), 3),
        "지나친 각도 rad (주행 중 긴 회전 가운데 지나침)": q(num(x["overshoot_size"]) for x in over),
        "넘긴 뒤 같은 쪽으로 더 돈 각도 rad": q(num(x["coast_angle"]) for x in r),
        "넘긴 뒤 0.3 s 명령 w rad/s": q(num(x["w_cmd_after"]) for x in r),
        "넘긴 직후 첫 명령 \\|w\\| rad/s (주행 중 긴 회전)": q(abs(num(x["w_first"])) for x in lng),
        "경로 갱신 간격 s (plan_kept)": per("plan_kept_period_p50_p95"),
        "odom 간격 s": per("odom_period_p50_p95"),
        "명령 간격 s": per("cmd_period_p50_p95"),
        "주행 중 회전 횟수 /구간 (긴 것 · 한 주기)": f"{len(lng) / legs:.2f} · {(len(mid) - len(lng)) / legs:.2f}",
        "주행 중 긴 회전 한 번의 길이 s": q(num(x["rot_dur"]) for x in lng),
        "주행 중 회전 시간 합 s/구간": f"{sum(num(x['rot_dur']) for x in mid) / legs:.2f}",
        "주행 중 긴 회전의 지나침": f"{len(over)}/{len(lng)}",
        "다음 회전까지 s (주행 중 긴 회전)": q(num(x["t_next_rot"]) for x in lng),
    }


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("specs", nargs="+")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    cols = [(name, column(h, r, s, legs)) for name, h, r, s, legs in map(load, a.specs)]
    L = ["가운데 값 (p25~p75, 개수)", "", "| 항목 | " + " | ".join(n for n, _ in cols) + " |", "|---|" + "---|" * len(cols)]
    for k in cols[0][1]:
        L.append(f"| {k} | " + " | ".join(c[k] for _, c in cols) + " |")
    text = "\n".join(L) + "\n"
    print(text)
    if a.out:
        Path(a.out).write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
