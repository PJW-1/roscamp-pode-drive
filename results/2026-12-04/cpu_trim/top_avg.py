#!/usr/bin/env python3
"""로봇 `top -b -d 1` 기록에서 창 안의 보드 CPU와 프로세스별 평균 %CPU(한 코어 = 100)를 낸다(읽기만).

    python3 top_avg.py robot/top_<판>.txt --from 20:14:12 --to 20:16:06 [--rows 25]

- 첫 칸은 부팅 뒤 누적 값이라 뺀다. 창은 칸 머리의 시각(HH:MM:SS, 로봇 시계)으로 고르고 양 끝을 넣는다.
- 보드 바쁨 = 100 − id(%Cpu(s) 줄, 네 코어 평균). p95는 nearest-rank(정렬해 ceil(0.95 n)번째)다.
- 프로세스는 (PID, 이름)마다 창 안 칸 수로 나눈 평균이다. 그 칸에 없던 프로세스는 0으로 친다.
"""
import argparse
import math
import re
import sys
from collections import defaultdict

HEAD_RE = re.compile(r"top - (\d\d:\d\d:\d\d)")
CPU_RE = re.compile(r"%Cpu\(s\):.*?([\d.]+) id")


def frames(lines):
    """top 칸 목록: [{'t': 'HH:MM:SS', 'idle': float|None, 'procs': {(pid, name): pct}}]."""
    out = []
    for line in lines:
        m = HEAD_RE.match(line)
        if m:
            out.append({"t": m.group(1), "idle": None, "procs": {}})
            continue
        if not out:
            continue
        m = CPU_RE.match(line)
        if m:
            out[-1]["idle"] = float(m.group(1))
            continue
        f = line.split()
        if len(f) >= 12 and f[0].isdigit():
            out[-1]["procs"][(int(f[0]), " ".join(f[11:]))] = float(f[8])
    return out


def summarize(fr, t_from, t_to):
    sel = [x for x in fr[1:] if t_from <= x["t"] <= t_to and x["idle"] is not None]
    if not sel:
        return None
    busy = sorted(100.0 - x["idle"] for x in sel)
    tot = defaultdict(float)
    for x in sel:
        for k, v in x["procs"].items():
            tot[k] += v
    n = len(sel)
    return {"n": n, "first": sel[0]["t"], "last": sel[-1]["t"], "busy_mean": sum(busy) / n,
            "busy_p95": busy[math.ceil(0.95 * n) - 1],
            "procs": sorted(((v / n, pid, name) for (pid, name), v in tot.items()), reverse=True)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("top", help="top -b 기록 파일")
    ap.add_argument("--from", dest="t_from", default="00:00:00", help="창 시작 HH:MM:SS")
    ap.add_argument("--to", dest="t_to", default="23:59:59", help="창 끝 HH:MM:SS")
    ap.add_argument("--rows", type=int, default=25, help="찍을 프로세스 수")
    a = ap.parse_args(argv)
    with open(a.top, encoding="utf-8", errors="replace") as f:
        s = summarize(frames(f), a.t_from, a.t_to)
    if s is None:
        print("창 안에 칸이 없다")
        return 2
    print(f"칸 {s['n']}  {s['first']}..{s['last']}  보드 바쁨 평균 {s['busy_mean']:.1f} %  p95 {s['busy_p95']:.1f} %")
    for pct, pid, name in s["procs"][:a.rows]:
        print(f"{pct:6.1f}  {pid:>7}  {name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
