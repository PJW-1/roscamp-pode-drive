"""G와 G_settle의 넘겨받음을 칸마다 견준다(시뮬 bag, 새 판 없음).
  source /opt/ros/jazzy/setup.bash
  python3 settle_compare.py > out/compare.txt
넘겨받음 = first_call.takeovers(호출 간격 > 0.15 s 뒤 첫 호출). 회전 뒤 넘겨받음 = 바로 앞 명령이 회전 꼴(first_call의 after_rot).
|w|_호출1 = 첫 MPPI 호출 시각의 |odom w|. |w|_넘김 = 그 뒤 처음 v != 0인 명령 시각의 |odom w|(정착은 그 사이 v=0 감속을 낸다).
"""
from __future__ import annotations

import bisect
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FC = HERE.parents[1] / "2026-12-04" / "g_first_call"
sys.path.insert(0, str(FC))
sys.path.insert(0, str(HERE.parents[1] / "2026-12-02" / "mppi_pi4_real" / "analysis"))
sys.path.insert(0, str(HERE.parents[2] / "tools" / "nav_bench"))

LIM = 25.0
CELLS = [("v1 ST_oe3", "mppi_settle_2026-12-04", "ST_oe3", "oe3"),
         ("v2 ST_oe3", "mppi_settle_2026-12-04_v2", "ST_oe3", "oe3"),
         ("v2 ST_e3box", "mppi_settle_2026-12-04_v2", "ST_e3box", "e3_box")]
CTLS = [("G", "FollowPathMPPI_G"), ("G_settle", "FollowPathMPPI_G_settle")]


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p * (len(xs) - 1))))] if xs else float("nan")


def summarize(rows: list[dict]) -> dict:
    """rows: 넘겨받음마다 {w1, wh, calls(앞 4호출 ms)}. 분포와 1~4번째 호출 통계."""
    calls = [c for r in rows for c in r["calls"]]
    n = len(rows)
    big = [r for r in rows if r["w1"] >= 0.8]
    return {"n": n,
            "w1_p50": statistics.median(r["w1"] for r in rows) if rows else float("nan"),
            "w1_ge08": len(big), "w1_ge04": sum(r["w1"] >= 0.4 for r in rows),
            "w2_ge08": sum(r["w2"] >= 0.8 for r in rows), "w4_ge08": sum(r["w4"] >= 0.8 for r in rows),
            "wh_n": sum(r["wh"] is not None for r in rows),
            "wh_p50": statistics.median(r["wh"] for r in rows if r["wh"] is not None) if any(r["wh"] is not None for r in rows) else float("nan"),
            "wh_ge08": sum(r["wh"] is not None and r["wh"] >= 0.8 for r in rows),
            "calls_n": len(calls), "max": max(calls) if calls else float("nan"), "p95": pct(calls, 0.95),
            "over25": sum(c > LIM for c in calls), "take_over25": sum(any(c > LIM for c in r["calls"]) for r in rows)}


def main() -> None:
    import numpy as np
    import first_call as fc
    import handoff_classify as hc
    from bagio import read_path

    home = Path.home() / "gz_runs"
    out = {}
    for name, d, sc, scene in CELLS:
        bagp = home / d / "sim" / sc / scene / "bag"
        bag = read_path(bagp, {"/pode1/odom", "/pode1/cmd_vel", *(f"/pode1/{c}/compute_ms" for _, c in CTLS)})
        ot = np.array([t for t, _ in bag["/pode1/odom"]])
        ow = np.array([abs(m.twist.twist.angular.z) for _, m in bag["/pode1/odom"]])
        cmd = [(t, (m.twist if hasattr(m, "twist") else m)) for t, m in bag["/pode1/cmd_vel"]]
        ct_cmd = [t for t, _ in cmd]
        for cn, ctl in CTLS:
            comp = bag[f"/pode1/{ctl}/compute_ms"]
            ct, cv = [t for t, _ in comp], [float(m.data) for _, m in comp]
            rows = []
            for i0, i1 in fc.bursts(ct):
                q = bisect.bisect_left(ct_cmd, ct[i0]) - 1
                if q < 0 or ct[i0] - cmd[q][0] > fc.GAP_S or not hc.is_rot(cmd[q][1].linear.x, cmd[q][1].angular.z):
                    continue  # 회전 뒤 넘겨받음만
                th = None
                t_end = ct[i1 - 1] + fc.GAP_S
                for t, tw in cmd[bisect.bisect_left(ct_cmd, ct[i0]):]:
                    if t > t_end:
                        break
                    if abs(tw.linear.x) > 1e-3:
                        th = t
                        break
                rows.append({"w1": float(np.interp(ct[i0], ot, ow)),
                             "wh": None if th is None else float(np.interp(th, ot, ow)),
                             "w2": float(np.interp(ct[min(i0 + 1, i1 - 1)], ot, ow)),
                             "w4": float(np.interp(ct[min(i0 + 3, i1 - 1)], ot, ow)),
                             "calls": cv[i0:min(i1, i0 + 4)]})
            out[(name, cn)] = summarize(rows)
    hdr = ("칸 | 제어기 | 회전 뒤 넘겨받음 | 호출1 |w| p50 | 호출1 |w|>=0.8 | 호출1 |w|>=0.4 | 넘김(v!=0) |w| p50 (n) | "
           "넘김 |w|>=0.8 | 호출2 |w|>=0.8 | 호출4 |w|>=0.8 | 1~4번째 호출 수 | 최대 ms | p95 ms | 25 ms 초과 호출 | 25 ms 초과 있는 넘겨받음")
    print("| " + hdr.replace(" | ", " | ") + " |")
    print("|" + "---|" * len(hdr.split(" | ")))
    for (name, cn), s in out.items():
        print(f"| {name} | {cn} | {s['n']} | {s['w1_p50']:.2f} | {s['w1_ge08']} | {s['w1_ge04']} | {s['wh_p50']:.2f} ({s['wh_n']}) | "
              f"{s['wh_ge08']} | {s['w2_ge08']} | {s['w4_ge08']} | {s['calls_n']} | {s['max']:.1f} | {s['p95']:.1f} | {s['over25']} | {s['take_over25']} |")


if __name__ == "__main__":
    main()
