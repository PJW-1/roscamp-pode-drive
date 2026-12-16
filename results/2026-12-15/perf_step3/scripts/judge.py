#!/usr/bin/env python3
"""plan.md 기준 5 ~ 11을 로봇 기록에서 센다(1 ~ 4는 관제 기록과 눈으로 본다).

    python3 judge.py stand <raw 폴더>
    python3 judge.py drive <cpu csv> <launch 로그> --from 16:10:00 --to 16:17:00 --log-start 16:05:12

놓침은 launch 로그의 controller_server "missed its desired rate" 줄 수다(기준선 문서와 같은 줄).
"""
import argparse
import re
import sys
import time
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "perf"))
from cpu_summary import hms, load, stats  # noqa: E402

MISS = re.compile(r"\[(\d+\.\d+)\] \[\S*controller_server\]: Control loop missed its desired rate")
# 감시는 끔에서 python3, 켬에서 cmd_watchdog으로 보인다
SMALL = ("FSM", "aisle_first", "python3", "cmd_watchdog", "robot_state_pub")


def verdict(ok):
    return "통과" if ok else "불통"


def stand(raw):
    cells = {c: stats(*load(raw / f"s3_{c}.csv")) for c in ("off", "on")}
    names = sorted({n for s in cells.values() for n in s["proc"]})
    print("| 프로세스 | 끔 | 켬 | 차이 |\n|---|---|---|---|")
    rows = [(n, *[cells[c]["proc"].get(n, (0.0,))[0] for c in ("off", "on")]) for n in names]
    rows.append(("나머지", cells["off"]["rest"], cells["on"]["rest"]))
    for n, a, b in sorted(rows, key=lambda r: -r[1]):
        print(f"| {n} | {a:.1f} | {b:.1f} | {b - a:+.1f} |")
    (a, b), (pa, pb) = [[cells[c]["board"][i] for c in ("off", "on")] for i in (0, 1)]
    print(f"보드 평균 {a:.1f} -> {b:.1f} (p95 {pa:.1f} -> {pb:.1f}), "
          f"표본 {cells['off']['n']} · {cells['on']['n']}")
    print(f"6. 보드 평균 차이 {a - b:.1f} %p (기준 10 이상): {verdict(a - b >= 10)}")
    x, y = [sum(cells[c]["proc"].get(n, (0.0,))[0] for n in SMALL) for c in ("off", "on")]
    drop = 100 * (x - y) / x
    print(f"7. 넷의 합 {x:.1f} -> {y:.1f} ({drop:.0f} % 낮음, 기준 30 이상): {verdict(drop >= 30)}")
    x, y = [cells[c]["proc"]["Nav2"][0] for c in ("off", "on")]
    print(f"8. Nav2 컨테이너 {x:.1f} -> {y:.1f} ({x - y:.1f} 낮음, 기준 20 이상): {verdict(x - y >= 20)}")


def drive(a):
    board, proc = load(a.csv)
    base, lo, hi = hms(a.log_start), hms(a.t_from), hms(a.t_to)
    s = stats(board, proc, lo - base, hi - base - 1e-3)
    per = Counter()
    for m in MISS.finditer(Path(a.log).read_text(errors="replace")):
        t = time.localtime(float(m.group(1)))
        sec = t.tm_hour * 3600 + t.tm_min * 60 + t.tm_sec
        if lo <= sec < hi:
            per[f"{t.tm_hour:02d}:{t.tm_min:02d}"] += 1
    minutes = (hi - lo) / 60
    rate = sum(per.values()) / minutes
    print(f"구간 {a.t_from} ~ {a.t_to} ({minutes:.1f}분), 온도 최대 {s['temp_max']:.1f}")
    for n, (m, q, x) in s["proc"].items():
        print(f"  {n}: 평균 {m:.1f} · p95 {q:.1f} · 최대 {x:.1f}")
    print(f"9. 보드 평균 {s['board'][0]:.1f} % (p95 {s['board'][1]:.1f}, 기준 72 이하): "
          f"{verdict(s['board'][0] <= 72)}")
    print(f"10. 놓침 {sum(per.values())}번, 분당 {rate:.1f} (기준 9 이하): {verdict(rate <= 9)}")
    print("    분별 " + " · ".join(f"{k} {v}" for k, v in sorted(per.items())))
    print(f"11. 소프트 온도 제한 {s['soft_s']} s (기준 15 이하): {verdict(s['soft_s'] <= 15)}")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="what", required=True)
    sub.add_parser("stand").add_argument("raw", type=Path)
    d = sub.add_parser("drive")
    d.add_argument("csv")
    d.add_argument("log")
    d.add_argument("--from", dest="t_from", required=True)
    d.add_argument("--to", dest="t_to", required=True)
    d.add_argument("--log-start", required=True)
    a = ap.parse_args()
    stand(a.raw) if a.what == "stand" else drive(a)


if __name__ == "__main__":
    main()
