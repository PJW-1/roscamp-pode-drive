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


def interp_abs(t: float, ot: list[float], ow: list[float]) -> float:
    """부호 있는 w를 선형 보간한 뒤 절댓값을 취한다(범위 밖은 끝값)."""
    if t <= ot[0]:
        return abs(ow[0])
    if t >= ot[-1]:
        return abs(ow[-1])
    k = bisect.bisect_right(ot, t)
    f = (t - ot[k - 1]) / (ot[k] - ot[k - 1])
    return abs(ow[k - 1] + f * (ow[k] - ow[k - 1]))


def make_row(ct, cv, i0, i1, cmd, is_rot, ot, ow, other_ct, gap_s=0.15):
    """넘겨받음 한 줄(ROS 없음). cmd=[(t, v, w)] 시각순, is_rot(v, w), ot/ow=odom 시각 · 부호 있는 w, other_ct=다른 controller의 compute 시각.
    회전 뒤 넘겨받음이 아니면 None. 호출 묶음이 짧아 2 · 4번째 호출이 없으면 w2 · w4는 None.
    첫 호출~첫 v != 0 명령 사이에 다른 controller의 compute가 있으면 wh는 None, mixed True."""
    t0 = ct[i0]
    ct_cmd = [c[0] for c in cmd]
    q = bisect.bisect_left(ct_cmd, t0) - 1  # 앞 명령은 t < 첫 호출
    if q < 0 or t0 - cmd[q][0] > gap_s or not is_rot(cmd[q][1], cmd[q][2]):
        return None
    th, t_end = None, ct[i1 - 1] + gap_s
    for t, v, _ in cmd[bisect.bisect_left(ct_cmd, t0):]:  # 넘김 탐색은 t >= 첫 호출
        if t > t_end:
            break
        if abs(v) > 1e-3:
            th = t
            break
    mixed = th is not None and any(t0 <= t <= th for t in other_ct)
    n = i1 - i0
    return {"w1": interp_abs(t0, ot, ow),
            "wh": None if th is None or mixed else interp_abs(th, ot, ow), "mixed": mixed,
            "w2": interp_abs(ct[i0 + 1], ot, ow) if n >= 2 else None,
            "w4": interp_abs(ct[i0 + 3], ot, ow) if n >= 4 else None,
            "calls": cv[i0:i0 + min(n, 4)]}


def summarize(rows: list[dict]) -> dict:
    """rows: make_row의 줄. 분포와 1~4번째 호출 통계. w2/w4는 그 순번 호출이 있는 넘겨받음만 센다."""
    calls = [c for r in rows for c in r["calls"]]
    wh = [r["wh"] for r in rows if r["wh"] is not None]
    w2 = [r["w2"] for r in rows if r["w2"] is not None]
    w4 = [r["w4"] for r in rows if r["w4"] is not None]
    return {"n": len(rows),
            "w1_p50": statistics.median(r["w1"] for r in rows) if rows else float("nan"),
            "w1_ge08": sum(r["w1"] >= 0.8 for r in rows), "w1_ge04": sum(r["w1"] >= 0.4 for r in rows),
            "w2_n": len(w2), "w2_ge08": sum(x >= 0.8 for x in w2),
            "w4_n": len(w4), "w4_ge08": sum(x >= 0.8 for x in w4),
            "w14_pairs": sum(r["w4"] is not None for r in rows),
            "w1_ge08_and_w4_ge08": sum(r["w4"] is not None and r["w1"] >= 0.8 and r["w4"] >= 0.8 for r in rows),
            "mixed": sum(r["mixed"] for r in rows),
            "wh_n": len(wh), "wh_p50": statistics.median(wh) if wh else float("nan"),
            "wh_ge08": sum(x >= 0.8 for x in wh),
            "calls_n": len(calls), "max": max(calls) if calls else float("nan"), "p95": pct(calls, 0.95),
            "over25": sum(c > LIM for c in calls), "take_over25": sum(any(c > LIM for c in r["calls"]) for r in rows)}


def main() -> None:
    import first_call as fc
    import handoff_classify as hc
    from bagio import read_path, topics_of

    home = Path.home() / "gz_runs"
    out = {}
    notes = []
    for name, d, sc, scene in CELLS:
        bagp = home / d / "sim" / sc / scene / "bag"
        have = topics_of(bagp)
        bag = read_path(bagp, {"/pode1/odom", "/pode1/cmd_vel", *(f"/pode1/{c}/compute_ms" for _, c in CTLS)})
        notes.append(f"{name}: compute 토픽 {sorted(t for t in have if t.endswith('/compute_ms'))}")
        ot = [t for t, _ in bag["/pode1/odom"]]
        ow = [m.twist.twist.angular.z for _, m in bag["/pode1/odom"]]
        cmd = []
        for t, m in bag["/pode1/cmd_vel"]:
            tw = m.twist if hasattr(m, "twist") else m
            cmd.append((t, tw.linear.x, tw.angular.z))
        comps = {ctl: [t for t, _ in bag[f"/pode1/{ctl}/compute_ms"]] for _, ctl in CTLS}
        for cn, ctl in CTLS:
            comp = bag[f"/pode1/{ctl}/compute_ms"]
            ct, cv = [t for t, _ in comp], [float(m.data) for _, m in comp]
            other = [t for c, ts in comps.items() if c != ctl for t in ts]
            rows, same_t = [], 0
            for i0, i1 in fc.bursts(ct):
                r = make_row(ct, cv, i0, i1, cmd, hc.is_rot, ot, ow, other)
                if r is not None:
                    rows.append(r)
                    same_t += sum(c[0] == ct[i0] for c in cmd)
            out[(name, cn)] = summarize(rows)
            out[(name, cn)]["same_t"] = same_t
    print("\n".join(f"<!-- {n} -->" for n in notes))
    hdr = ("칸 | 제어기 | 회전 뒤 넘겨받음 | 호출1 |w| p50 | 호출1 >=0.8 | 호출1 >=0.4 | 호출2 >=0.8 (분모) | 호출4 >=0.8 (분모) | "
           "호출1·4 모두 >=0.8 (짝 수) | 다른 controller 섞여 버림 | 넘김 |w| p50 (n) | 넘김 >=0.8 | "
           "1~4번째 호출 수 | 최대 ms | p95 ms | 25 ms 초과 호출 | 첫 호출과 같은 시각 명령")
    print("| " + hdr + " |")
    print("|" + "---|" * len(hdr.split(" | ")))
    for (name, cn), s in out.items():
        print(f"| {name} | {cn} | {s['n']} | {s['w1_p50']:.2f} | {s['w1_ge08']} | {s['w1_ge04']} | {s['w2_ge08']} ({s['w2_n']}) | "
              f"{s['w4_ge08']} ({s['w4_n']}) | {s['w1_ge08_and_w4_ge08']} ({s['w14_pairs']}) | {s['mixed']} | "
              f"{s['wh_p50']:.2f} ({s['wh_n']}) | {s['wh_ge08']} | {s['calls_n']} | {s['max']:.1f} | {s['p95']:.1f} | {s['over25']} | {s['same_t']} |")


if __name__ == "__main__":
    main()
