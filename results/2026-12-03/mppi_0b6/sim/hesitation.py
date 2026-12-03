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
PAD = 5.0

sys.path.insert(0, str(ANALYSIS))


def leg_hesitation(cmd, t0, t1, v_min=V_MIN):
    """cmd [(t, v, w)]의 [t0, t1] 구간에서 머뭇거림. 구간 안에 명령이 없으면 None."""
    from handoff_classify import rot_pieces

    ts = [c[0] for c in cmd]
    if bisect.bisect_left(ts, t0) >= bisect.bisect_right(ts, t1):
        return None
    # 구간 앞 PAD 초부터 본다: 구간 시작에 걸친 명령과 그 앞 회전 조각을 놓치지 않게
    lo, hi = bisect.bisect_left(ts, t0 - PAD), min(len(cmd), bisect.bisect_right(ts, t1) + 1)
    sub = cmd[lo:hi]
    n = len(sub)

    def span(i):
        """명령 i가 맡는 시간 가운데 구간 안의 몫. 다음 명령이 없으면 0, 끊겼으면 None."""
        if i + 1 >= n:
            return 0.0
        if sub[i + 1][0] - sub[i][0] >= JOIN:
            return None
        return max(0.0, min(sub[i + 1][0], t1) - max(sub[i][0], t0))

    pieces = rot_pieces(sub)
    rot = set()
    for i, j in pieces:
        rot.update(range(i, j + 1))
    low = sum(span(i) or 0.0 for i in range(n) if i not in rot and abs(sub[i][1]) < v_min)
    hes = 0.0
    for _, j in pieces:
        if span(j) is None:
            continue
        q = j + 1
        while q < n and q not in rot and abs(sub[q][1]) < v_min and sub[q][0] < t1:
            d = span(q)
            if d is None:
                break
            hes += d
            q += 1
    return {"hes_s": hes, "low_v_s": low, "rot_pieces": sum(t0 <= sub[j][0] <= t1 for _, j in pieces)}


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
    rows = []
    for t0, t1 in windows:
        r = leg_hesitation(cmd, t0, t1)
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
