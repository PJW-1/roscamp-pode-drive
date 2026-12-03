"""넘긴 뒤 머뭇거림: RotationShim 회전 조각이 끝난 뒤 선속도 명령이 0.02 m/s 밑에 머문 시간(0b-6 (가), 설계 문서 10절).
  source /opt/ros/jazzy/setup.bash
  python3 hesitation.py --bag <bag 폴더> --ns /pode1 --windows <구간 창 csv(t0,t1)> [--out 구간별.csv]
- hes_s: 회전 조각 뒤 첫 명령부터 |v|가 처음 V_MIN 이상이 되는 명령까지의 시간을 구간 안에서 더한 값.
  다음 회전 조각, 구간 끝, 명령이 끊긴 곳(간격 JOIN 이상)에서 끊는다.
- low_v_s: 구간 안에서 회전 조각이 아닌 명령 가운데 |v| < V_MIN인 시간 전체(참고. 넘긴 직후가 아닌 저속도 든다).
- 명령 하나가 맡는 시간은 다음 명령까지의 간격 가운데 구간 안에 든 몫이다. 끊긴 곳과 bag의 마지막 명령은 0으로 센다.
  회전 조각의 마지막 명령과 그다음 명령 사이가 끊겼으면 그 조각의 머뭇거림은 0이다.
- 회전 조각은 handoff_classify.rot_pieces와 같다(v가 정확히 0이고 w가 0이 아닌 명령). MPPI가 그런 명령을 내면 회전 조각으로 센다.
- 시각은 bag 수신 시각이다.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ANALYSIS = HERE.parents[2] / "2026-12-02" / "mppi_pi4_real" / "analysis"
V_MIN = 0.02
JOIN = 0.15  # handoff_classify의 잇기 간격과 같다

sys.path.insert(0, str(ANALYSIS))


def prepare(cmd):
    """bag 하나에 한 번: 명령 시각, 회전 조각, 명령마다 회전 조각인지."""
    from handoff_classify import rot_pieces

    pieces = rot_pieces(cmd)
    rot = [False] * len(cmd)
    for i, j in pieces:
        for k in range(i, j + 1):
            rot[k] = True
    return [c[0] for c in cmd], pieces, rot


def leg_hesitation(cmd, t0, t1, v_min=V_MIN, prep=None):
    """cmd [(t, v, w)]의 [t0, t1] 구간에서 머뭇거림. 구간에 걸친 명령이 없으면 None."""
    ts, pieces, rot = prep or prepare(cmd)
    n = len(cmd)

    def span(i):
        """명령 i가 맡는 시간 가운데 구간 안의 몫. 다음 명령이 없으면 0, 끊겼으면 None."""
        if i + 1 >= n:
            return 0.0
        if ts[i + 1] - ts[i] >= JOIN:
            return None
        return max(0.0, min(ts[i + 1], t1) - max(ts[i], t0))

    lo, hi = max(0, bisect.bisect_right(ts, t0) - 1), bisect.bisect_right(ts, t1)
    if not any(t0 <= ts[i] <= t1 or (span(i) or 0.0) > 0.0 for i in range(lo, hi)):
        return None
    low = sum(span(i) or 0.0 for i in range(lo, hi) if not rot[i] and abs(cmd[i][1]) < v_min)
    # 구간에 닿을 수 있는 조각: 구간 앞에서 끝난 마지막 조각과 구간 안에서 끝난 조각
    ends = [ts[j] for _, j in pieces]
    first = max(0, bisect.bisect_left(ends, t0) - 1)
    hes = 0.0
    for _, j in pieces[first:bisect.bisect_right(ends, t1)]:
        if span(j) is None:
            continue
        q = j + 1
        while q < n and not rot[q] and abs(cmd[q][1]) < v_min and ts[q] < t1:
            d = span(q)
            if d is None:
                break
            hes += d
            q += 1

    def end(j):
        """회전 조각이 이어지는 끝: 마지막 명령이 다음 명령까지 유지된다(끊겼으면 그 명령 시각)."""
        return ts[j + 1] if j + 1 < n and ts[j + 1] - ts[j] < JOIN else ts[j]

    return {"hes_s": hes, "low_v_s": low,
            "rot_pieces": sum(ts[i] <= t1 and (ts[j] >= t0 or end(j) > t0) for i, j in pieces)}


def mean_se(xs):
    if not xs:
        return None, None
    m = statistics.fmean(xs)
    return m, (statistics.stdev(xs) / len(xs) ** 0.5 if len(xs) > 1 else None)


def analyze(bag_path: Path, cmd_topic: str, windows):
    from bagio import read_path

    bag = read_path(bag_path, {cmd_topic})
    cmd = []
    for t, m in bag[cmd_topic]:
        tw = m.twist if hasattr(m, "twist") else m
        cmd.append((t, tw.linear.x, tw.angular.z))
    rows, prep = [], prepare(cmd)
    for t0, t1 in windows:
        r = leg_hesitation(cmd, t0, t1, prep=prep)
        rows.append({"t0": t0, "t1": t1, **(r or {"hes_s": None, "low_v_s": None, "rot_pieces": None})})
    return rows


def summarize(rows):
    known = [r for r in rows if r["hes_s"] is not None]
    out = {"legs": len(rows), "unknown": len(rows) - len(known)}
    for k in ("hes_s", "low_v_s"):
        m, se = mean_se([r[k] for r in known])
        out[k] = {"mean": m, "se": se, "max": max((r[k] for r in known), default=None)}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--ns", required=True)
    ap.add_argument("--windows", required=True, type=Path)
    ap.add_argument("--out")
    ap.add_argument("--cmd-topic")
    a = ap.parse_args(argv)
    ns = a.ns.rstrip("/")
    with open(a.windows, encoding="utf-8") as fh:
        windows = [(float(r["t0"]), float(r["t1"])) for r in csv.DictReader(fh)]
    rows = analyze(a.bag, a.cmd_topic or f"{ns}/cmd_vel", windows)
    if a.out:
        with open(a.out, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["t0", "t1", "hes_s", "low_v_s", "rot_pieces"])
            for r in rows:
                w.writerow([r["t0"], r["t1"]] + ["" if r[k] is None else round(r[k], 4)
                                                 for k in ("hes_s", "low_v_s", "rot_pieces")])
    json.dump(summarize(rows), sys.stdout, ensure_ascii=False, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
