#!/usr/bin/env python3
"""로봇 CPU 기록(tools/real_pode/cpu_log.py csv)을 최적화 전후 같은 방법으로 센다.

    python3 cpu_summary.py <csv> [<csv> ...]
    python3 cpu_summary.py <csv> --log-start 20:13:42 --from 20:16:28 --to 20:25:41
    python3 cpu_summary.py <csv> --log-start 20:13:42 --per-minute

세는 법(바꾸지 않는다):
- 보드: kind=board 줄의 cpu_pct(4코어 평균, 0~100). 한 코어 단위로는 ×4.
- 프로세스: kind=proc 줄만 쓴다(한 코어 100 %). kind=thread 줄은 proc 줄을 나눈 것이라
  더하면 두 번 센다. 같은 이름의 프로세스가 여럿이면 같은 표본 시각끼리 더한다.
- 나머지: 보드 ×4 − 기록된 프로세스 합. cpu_log --match에 없는 프로세스 몫이다.
- p95: 정렬한 값의 round(0.95 × (n−1))번째(results/2026-12-14/*/scripts/cpu_stats.py와 같음).
- 소프트 온도 제한 초: throttled 비트 3(0x8)이 선 board 줄 수.
- --log-start: csv t_s=0의 벽시계 시각(HH:MM:SS). --from/--to/--per-minute에 쓴다.
"""
import argparse
import csv
import statistics as st
from collections import defaultdict


def p95(v):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(0.95 * (len(v) - 1))))] if v else float("nan")


def hms(s):
    h, m, x = (int(p) for p in s.split(":"))
    return h * 3600 + m * 60 + x


def short(name):
    if name.startswith("component_c"):
        return "Nav2"
    if name.startswith("pode_fsm"):
        return "FSM"
    return name


def load(path):
    board, proc = [], defaultdict(list)  # board: (t, cpu, temp, thr); proc[name]: (t, cpu)
    for r in csv.DictReader(open(path)):
        t = float(r["t_s"])
        if r["kind"] == "board":
            temp = float(r["temp_c"]) if r["temp_c"] else float("nan")
            board.append((t, float(r["cpu_pct"]), temp, r["throttled"]))
        elif r["kind"] == "proc":
            proc[short(r["name"])].append((t, float(r["cpu_pct"] or 0)))
    # 같은 이름의 프로세스(예: ros2 launch와 ros2 bag)는 같은 표본 시각끼리 더한다
    summed = {}
    for name, rows in proc.items():
        per_t = defaultdict(float)
        for t, c in rows:
            per_t[t] += c
        summed[name] = sorted(per_t.items())
    return board, summed


def stats(board, proc, lo=-1e18, hi=1e18):
    b = [x for x in board if lo <= x[0] <= hi]
    if not b:
        return None
    cpu = [x[1] for x in b]
    temps = [x[2] for x in b if x[2] == x[2]]
    soft = sum(1 for x in b if x[3] and int(x[3], 16) & 0x8)
    out = {"n": len(b), "board": (st.mean(cpu), p95(cpu), max(cpu)),
           "temp_max": max(temps) if temps else float("nan"), "soft_s": soft, "proc": {}}
    total = 0.0
    for name, rows in sorted(proc.items()):
        v = [c for t, c in rows if lo <= t <= hi]
        if v:
            out["proc"][name] = (st.mean(v), p95(v), max(v))
            total += st.mean(v)
    out["rest"] = st.mean(cpu) * 4 - total
    return out


def line(label, s):
    b = s["board"]
    parts = [f"{label}: n={s['n']} | 보드 평균 {b[0]:.1f} p95 {b[1]:.1f} 최대 {b[2]:.1f}"]
    for name, (m, q, x) in s["proc"].items():
        parts.append(f"{name} 평균 {m:.1f} p95 {q:.1f} 최대 {x:.1f}")
    parts.append(f"나머지 {s['rest']:.1f} | 온도 최대 {s['temp_max']:.1f} | 소프트 제한 {s['soft_s']} s")
    return " | ".join(parts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--log-start")
    ap.add_argument("--from", dest="t_from")
    ap.add_argument("--to", dest="t_to")
    ap.add_argument("--per-minute", action="store_true")
    a = ap.parse_args()
    for path in a.csv:
        board, proc = load(path)
        base = hms(a.log_start) if a.log_start else None
        lo = hms(a.t_from) - base if (a.t_from and base is not None) else -1e18
        hi = hms(a.t_to) - base if (a.t_to and base is not None) else 1e18
        s = stats(board, proc, lo, hi)
        print(line(path, s) if s else f"{path}: 구간 기록 없음")
        if a.per_minute and base is not None:
            first = int((base + board[0][0]) // 60) * 60
            last = base + board[-1][0]
            m = first
            while m <= last:
                s = stats(board, proc, m - base, m + 59.999 - base)
                if s:
                    print(line(f"  {m // 3600:02d}:{m % 3600 // 60:02d}", s))
                m += 60


if __name__ == "__main__":
    main()
