"""2b 표본 나눠 보기(12-10 사용자 지시): N 칸 판에서 라이다 틈 3.3 cm 밑(그리고 5.0 cm 위) 표본이 어디서 나오나.

python3 breakdown_2b.py <판 폴더>... [--csv <출력.csv>]

analyze_gap4.py와 같은 표본(가장자리 다리, 참 자세로 고른 자리, wall_seen인 FollowWall 주기)을 쓰고,
표본마다 다리 · 다리 안 위치 · 벽 · 참 자세 틈 · 라이다 틈 · FollowWall 오차와 옮긴 양 · cmd_vel을 남긴다.
다리 안 위치: 다리 동안 참 자세 경로 길이 s(m)로 '시작'(s < 0.15), '끝'(남은 길이 < 0.15), 나머지는 '가운데'.
따로 '모서리 근처': 몸 중심이 경기장 모서리(벽 두 개)에서 둘 다 0.25 m 안.
판정에는 쓰지 않는다(판정은 analyze_gap4.py).
"""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import importlib.util

import numpy as np

HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("analyze_gap4", HERE / "analyze_gap4.py")
G = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(G)

START_END_M = 0.15
CORNER_M = 0.25


def band_of(v: float, lo: float, hi: float) -> str:
    """판정 도구 ratio_in(lo <= v <= hi)과 같은 띠 가르기. 유한하지 않은 값은 띠 안이 아니다."""
    if not math.isfinite(v):
        return "nonfinite"
    return "below" if v < lo else ("above" if v > hi else "in")


def position_class(s: float, total: float) -> str:
    """다리 안 위치: 시작 · 가운데 · 끝."""
    if s < START_END_M:
        return "start"
    if total - s < START_END_M:
        return "end"
    return "middle"


def near_corner(x: float, y: float, x0: float, y0: float, x1: float, y1: float) -> bool:
    """경기장 모서리 근처: 가까운 x 벽과 가까운 y 벽이 둘 다 CORNER_M 안."""
    return min(x - x0, x1 - x) < CORNER_M and min(y - y0, y1 - y) < CORNER_M


def samples(run: Path) -> list[dict]:
    A = G._old()
    from fleet_core.coverage import FOOTPRINT
    c = G.CELLS[G.cell_of(run.name)]
    ns = G.NS
    bag = A.read_bag(run / "bag", ["/central/events", f"/{ns}/FollowWall/state", f"/{ns}/cmd_vel", f"/{ns}/sim/truth"])
    truth = [(t, m.pose.pose.position.x, m.pose.pose.position.y, A.yaw_of(m.pose.pose.orientation))
             for t, m in bag[f"/{ns}/sim/truth"]]
    tt = np.array([p[0] for p in truth])
    cv = bag[f"/{ns}/cmd_vel"]
    ct = np.array([t for t, _ in cv])

    def at(seq_t, seq, t):
        k = int(np.searchsorted(seq_t, t)) - 1
        return seq[k] if k >= 0 else None

    def picked(x, y, yaw):
        gap, wall = A.wall_gap(x, y, yaw)
        along = yaw if wall in ("S", "N") else yaw - math.pi / 2
        ok = A.centre_wall(x, y) < c["pick_m"] and abs(math.sin(along)) < math.sin(math.radians(G.PICK_DEG))
        return ok, gap, wall

    clean = [(t, m) for t, m in bag["/central/events"] if m.code.startswith("CLEAN")]
    out = []
    for i, (t0, m) in enumerate(clean):
        if m.code != "CLEAN_SENT" or not m.detail.startswith("edge"):
            continue
        t1 = next((t2 for t2, m2 in clean[i + 1:] if m2.code in A.LEG_ENDS), t0 + 600)
        leg = " ".join(m.detail.split(" ")[:2])
        path = [p for p in truth if t0 <= p[0] <= t1]
        if not path:
            continue
        cum = np.concatenate([[0.0], np.cumsum([math.dist(a[1:3], b[1:3]) for a, b in zip(path, path[1:])])])
        total = float(cum[-1])
        pt = np.array([p[0] for p in path])
        for t, st in A.within(bag[f"/{ns}/FollowWall/state"], t0, t1):
            p = at(tt, truth, t)
            if p is None:
                continue
            ok, tgap, wall = picked(*p[1:])
            if not ok or not st.wall_seen:
                continue
            pr = G.protrusion((st.line_start.x, st.line_start.y), (st.line_end.x, st.line_end.y), FOOTPRINT)
            if pr is None:
                continue
            k = max(0, int(np.searchsorted(pt, t)) - 1)
            s = float(cum[min(k, len(cum) - 1)])
            cmd = at(ct, cv, t)
            lidar = st.measured_dist - pr
            llo, lhi = c["lidar_band"]
            out.append({
                "run": run.name, "leg": leg, "t": round(t - t0, 3), "s_m": round(s, 3), "leg_len_m": round(total, 3),
                "pos": position_class(s, total),
                "corner": near_corner(p[1], p[2], A.X0, A.Y0, A.X1, A.Y1),
                "wall": wall, "x": round(p[1], 3), "y": round(p[2], 3),
                "truth_gap_mm": round(tgap * 1000, 1), "lidar_gap_mm": round(lidar * 1000, 1),
                # 띠는 그 판 칸의 라이다 띠로, 반올림 전 값으로 판정 도구와 같게 가른다
                "band": band_of(lidar, llo, lhi),
                "lidar_band_mm": f"{llo * 1000:.0f}-{lhi * 1000:.0f}",
                "error_mm": round(st.error * 1000, 1), "filtered_error_mm": round(st.filtered_error * 1000, 1),
                "applied_shift_mm": round(st.applied_shift * 1000, 2), "angle_diff_deg": round(math.degrees(st.angle_diff), 2),
                "fit_rms_mm": round(st.fit_rms * 1000, 2),
                "cmd_v": None if cmd is None else round(cmd[1].linear.x, 3),
                "cmd_w": None if cmd is None else round(cmd[1].angular.z, 3),
            })
    return out


def summarize(rows: list[dict]) -> str:
    bands = sorted({r["lidar_band_mm"] for r in rows})
    lines = [f"lidar band (mm, per cell): {', '.join(bands)}"]
    n = len(rows)
    for key in ("leg", "pos", "corner", "wall"):
        groups: dict = {}
        for r in rows:
            groups.setdefault(r[key], []).append(r)
        lines.append(f"by {key}:")
        for g, rs in sorted(groups.items(), key=lambda kv: str(kv[0])):
            b = [r for r in rs if r["band"] == "below"]
            a = [r for r in rs if r["band"] == "above"]
            nf = sum(r["band"] == "nonfinite" for r in rs)
            lines.append(f"  {str(g):10s} n {len(rs):3d}  below {len(b):3d}  above {len(a):3d}  "
                         f"below share {len(b) / len(rs):.0%}" + (f"  nonfinite {nf}" if nf else ""))
    lines.append(f"total n {n}, below {sum(r['band'] == 'below' for r in rows)}, "
                 f"above {sum(r['band'] == 'above' for r in rows)}, "
                 f"nonfinite {sum(r['band'] == 'nonfinite' for r in rows)}")
    return "\n".join(lines)


def episodes(rows: list[dict]) -> list[dict]:
    """같은 다리에서 이어진(0.3 s 안) 띠 밖 표본 묶음."""
    eps, cur = [], None
    for r in rows:
        if r["band"] == "in":
            continue
        if cur and cur["run"] == r["run"] and cur["leg"] == r["leg"] and r["t"] - cur["t_end"] <= 0.3 \
                and cur["band"] == r["band"]:
            cur["rows"].append(r)
            cur["t_end"] = r["t"]
            continue
        cur = {"run": r["run"], "leg": r["leg"], "band": r["band"], "t_end": r["t"], "rows": [r]}
        eps.append(cur)
    return eps


def main(argv: list[str]) -> int:
    runs, csv_out = [], None
    it = iter(argv)
    for a in it:
        if a == "--csv":
            csv_out = next(it)
        else:
            runs.append(Path(a))
    rows = [r for run in runs for r in samples(run)]
    print(summarize(rows))
    print("episodes (band, run, leg, t s, s m / leg m, pos, corner, wall, n, lidar min, truth min, "
          "err range mm, shift mm, w range):")
    for e in episodes(rows):
        rs = e["rows"]
        ws = [r["cmd_w"] for r in rs if r["cmd_w"] is not None]
        print(f"  {e['band']:5s} {e['run']} {e['leg']} t {rs[0]['t']:.1f}-{rs[-1]['t']:.1f} "
              f"s {rs[0]['s_m']:.2f}/{rs[0]['leg_len_m']:.2f} {rs[0]['pos']} corner={rs[0]['corner']} "
              f"wall={rs[0]['wall']} n={len(rs)} lidar {min(r['lidar_gap_mm'] for r in rs)} "
              f"truth {min(r['truth_gap_mm'] for r in rs)} "
              f"err {min(r['error_mm'] for r in rs)}..{max(r['error_mm'] for r in rs)} "
              f"shift {min(r['applied_shift_mm'] for r in rs)}..{max(r['applied_shift_mm'] for r in rs)} "
              f"w {min(ws) if ws else None}..{max(ws) if ws else None}")
    if csv_out:
        with open(csv_out, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
