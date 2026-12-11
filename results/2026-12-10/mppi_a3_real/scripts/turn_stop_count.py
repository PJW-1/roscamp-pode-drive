#!/usr/bin/env python3
"""구간마다 "가던 중 제자리 회전"과 "0.5 s 넘는 멈춤"을 센다.

정의: results/2026-12-12/turn_stop_count/definition.md
예: python3 turn_stop_count.py --summary summary/a3g_abba_mppi_navfn.csv --motion motion/1210_navfn_a3g_abba
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cell_summary import rot_pieces  # 회전 조각 정의(is_rot, JOIN)는 거기 것을 그대로 쓴다  # noqa: E402

MIN_TURN_S = 0.3
STOP_V, STOP_W = 0.01, 0.05
STOP_MIN_S = 0.5
ODOM_GAP_S = 0.5
# 경계 비교 여유(s). 실물 시각은 1.8e9 s 크기라 float 뺄셈 오차가 약 2.4e-7 s다. CSV 시각은 1 ms 단위라 1e-6이면 충분하다
EPS = 1e-6
KINDS = ("trip", "cart", "return")
FIELDS = ["idx", "kind", "구간", "controller", "turns", "pieces_all", "piece_s", "stops", "note"]


def count_leg(cmd: list, odom: list, t0: float, t1: float) -> dict:
    """cmd: (t, v, w) 목록, odom: (t, x, y, yaw, vx, wz) 목록. 창 [t0, t1] 안만 쓴다."""
    cmd = [c for c in cmd if t0 <= c[0] <= t1]
    fwd_t = [c[0] for c in cmd if c[1] > 0.0]
    if not fwd_t:
        return {"turns": None, "pieces_all": None, "piece_s": None, "stops": None, "note": "전진 명령 없음"}
    tf, tl = fwd_t[0], fwd_t[-1]

    pieces = [(cmd[i][0], cmd[j][0]) for i, j in rot_pieces(cmd) if tf < cmd[i][0] < tl]
    turns = sum(1 for a, b in pieces if b - a >= MIN_TURN_S - EPS)

    notes = []
    stops = 0
    run: list[float] = []

    def close():
        nonlocal stops
        if run and run[-1] - run[0] > STOP_MIN_S + EPS:
            stops += 1
        run.clear()

    prev = None
    for o in odom:
        t = o[0]
        if not (tf < t < tl):
            continue
        if prev is not None and t - prev > ODOM_GAP_S + EPS:
            close()
            if "odom 끊김" not in notes:
                notes.append("odom 끊김")
        prev = t
        if abs(o[4]) < STOP_V and abs(o[5]) < STOP_W:
            run.append(t)
        else:
            close()
    close()
    return {"turns": turns, "pieces_all": len(pieces), "piece_s": sum(b - a for a, b in pieces),
            "stops": stops, "note": "; ".join(notes)}


def aggregate(rows: list[dict]) -> dict:
    out = {}
    for kind in KINDS:
        ok = [r for r in rows if r["kind"] == kind and r["turns"] is not None]
        n = len(ok)
        agg = {"n": n}
        for key in ("turns", "pieces_all", "piece_s", "stops"):
            s = sum(r[key] for r in ok)
            agg[key + "_sum"] = s
            agg[key + "_mean"] = s / n if n else None
        out[kind] = agg
    return out


def read_cmd(path: Path) -> list:
    with open(path, newline="", encoding="utf-8") as f:
        return [(float(r["t"]), float(r["vx"]), float(r["wz"])) for r in csv.DictReader(f)]


def read_odom(path: Path) -> list:
    with open(path, newline="", encoding="utf-8") as f:
        return [tuple(float(r[k]) for k in ("t", "x", "y", "yaw", "vx", "wz")) for r in csv.DictReader(f)]


def read_summary(path: Path) -> list[dict]:
    with open(path, newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def run(summary: Path, motion: Path) -> list[dict]:
    cmd, odom = read_cmd(motion / "cmd_vel.csv"), read_odom(motion / "odom.csv")
    rows = []
    for s in read_summary(summary):
        row = {"idx": s["idx"], "kind": s["kind"], "구간": s["구간"], "controller": s["controller"]}
        try:
            t0, t1 = float(s["t0"]), float(s["t1"])
        except (KeyError, ValueError):
            row.update(turns=None, pieces_all=None, piece_s=None, stops=None, note="t0/t1 없음")
        else:
            row.update(count_leg(cmd, odom, t0, t1))
        rows.append(row)
    return rows


def fmt(v, nd=1):
    if v is None:
        return "모름"
    return f"{v:.{nd}f}" if isinstance(v, float) else str(v)


def markdown(rows: list[dict]) -> str:
    head = ["idx", "kind", "구간", "controller", "가던 중 회전(≥0.3 s)", "모든 조각 수", "조각 길이 합 s", "0.5 s 멈춤", "주석"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in rows:
        lines.append("| " + " | ".join([r["idx"], r["kind"], r["구간"], r["controller"], fmt(r["turns"]),
                                        fmt(r["pieces_all"]), fmt(r["piece_s"]), fmt(r["stops"]), r["note"]]) + " |")
    agg = aggregate(rows)
    lines += ["", "| kind | 구간 수 | 회전 합 | 회전 평균 | 모든 조각 합 | 조각 길이 합 s | 멈춤 합 | 멈춤 평균 |", "|---|---|---|---|---|---|---|---|"]
    for kind in KINDS:
        a = agg[kind]
        if a["n"]:
            lines.append(f"| {kind} | {a['n']} | {a['turns_sum']} | {a['turns_mean']:.2f} | {a['pieces_all_sum']} "
                         f"| {a['piece_s_sum']:.1f} | {a['stops_sum']} | {a['stops_mean']:.2f} |")
        else:
            lines.append(f"| {kind} | 0 | 모름 | 모름 | 모름 | 모름 | 모름 | 모름 |")
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--summary", required=True, type=Path, help="cell_summary.py 요약 CSV(t0, t1 열)")
    ap.add_argument("--motion", required=True, type=Path, help="motion/<TAG> 폴더(cmd_vel.csv, odom.csv)")
    ap.add_argument("--csv", type=Path, help="구간별 결과 CSV")
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    rows = run(a.summary, a.motion)
    print(markdown(rows))
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
            w.writeheader()
            for r in rows:
                w.writerow({k: ("모름" if r.get(k) is None else r[k]) for k in FIELDS})


if __name__ == "__main__":
    main()
