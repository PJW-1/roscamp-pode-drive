#!/usr/bin/env python3
"""TT-75 끼임 판정 오프라인 재생: extract.py의 npz를 controller 주기 기록으로 바꿔 C++ 판정
(`stall_replay`, pode_follow_wall 시험 빌드)에 넣고, 참 자세로 창마다 정답을 붙여 센다.

주기: FollowWall/state 시각. 그 주기의 odom 속도는 그 시각 앞 마지막 /odom, scan은 그 시각 앞
마지막 scan(0.3 s 안, 새것만)이다(follow_wall.cpp watchStep과 같은 순서: odom → scan → 판정).
주기가 1 s 넘게 끊기면 goal이 바뀐 것으로 보고 걸어 둠을 푼다. 실제 로봇은 의심에서 섰지만
재생은 기록대로 계속 움직이므로, 신호만 본다(설계 문서 6절).

창 정답(참 자세, 창 = 그 판정이 쓴 처음 · 끝 scan 시각 대신 [t - window, t]):
  d(p) = hypot(dx, dy, 0.2 m x dyaw). 참 이동 T, odom 이동 O(둘 다 창 처음 몸 틀).
  헛돎: d(T) < 0.5 d(T - O) (참 자세가 odom보다 "그대로"에 훨씬 가깝다)
  정상: d(T - O) < 0.5 d(T)
  그 밖: 애매

쓰기: python3 replay.py --tool <stall_replay> --json out.jsonl <npz>...
"""
from __future__ import annotations

import argparse
import io
import json
import math
import struct
import subprocess
import tempfile
from pathlib import Path

import numpy as np

WINDOW = 3.0
LEVER = 0.2


def record(z) -> bytes:
    out = io.BytesIO()
    lb = z["laser_base"]
    nb = z["ranges"].shape[1]
    out.write(struct.pack("<i7d", nb, float(z["angle_min"]), float(z["angle_inc"]),
                          float(z["range_min"]), float(z["range_max"]), *map(float, lb)))
    cyc = z["cycles"][:, 0]
    odom = z["odom"]
    st = z["scan_t"]
    ranges = z["ranges"].astype("<f4")
    last_t, last_scan = None, -1
    for t in cyc:
        if last_t is not None and t - last_t > 1.0:
            out.write(b"c")
        dt = 0.0 if last_t is None else min(max(t - last_t, 0.0), 0.2)
        last_t = t
        i = int(np.searchsorted(odom[:, 0], t, side="right")) - 1
        v, w = (float(odom[i, 4]), float(odom[i, 5])) if i >= 0 else (0.0, 0.0)
        out.write(b"o" + struct.pack("<4d", t, v, w, dt))
        k = int(np.searchsorted(st, t, side="right")) - 1
        if k >= 0 and k != last_scan and t - st[k] <= 0.3:
            last_scan = k
            out.write(b"s" + struct.pack("<d", st[k]) + ranges[k].tobytes())
        out.write(b"e" + struct.pack("<d", t))
    return out.getvalue()


def run_tool(tool, rec: bytes, mode: str) -> np.ndarray:
    with tempfile.NamedTemporaryFile(suffix=".bin") as f:
        f.write(rec)
        f.flush()
        txt = subprocess.run([tool, f.name, mode], check=True, capture_output=True, text=True).stdout
    return np.genfromtxt(io.StringIO(txt), delimiter=",", names=True)


def interp_pose(arr, t):
    """arr: (t, x, y, yaw) 정렬됨, yaw는 이미 펼침."""
    return np.array([np.interp(t, arr[:, 0], arr[:, 1]), np.interp(t, arr[:, 0], arr[:, 2]),
                     np.interp(t, arr[:, 0], arr[:, 3])])


def rel(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, b[2] - a[2]])


def d(p):
    return math.hypot(p[0], p[1], LEVER * p[2])


def label(truth, odom, t):
    T = rel(interp_pose(truth, t - WINDOW), interp_pose(truth, t))
    O = rel(interp_pose(odom, t - WINDOW), interp_pose(odom, t))
    dt_, dto = d(T), d(T - O)
    if dt_ < 0.5 * dto:
        return "stall", T, O
    if dto < 0.5 * dt_:
        return "normal", T, O
    return "ambiguous", T, O


def onsets(flag, t):
    on = np.nonzero(flag & ~np.concatenate([[False], flag[:-1]]))[0]
    return [float(t[i]) for i in on]


def summarize(name, z, res, mode):
    truth = z["truth"][np.argsort(z["truth"][:, 0])].copy()
    truth[:, 3] = np.unwrap(truth[:, 3])
    odom = z["odom"][:, :4].copy()
    odom[:, 3] = np.unwrap(odom[:, 3])
    t = res["t"]
    ready = res["ready"].astype(bool)
    susp = res["suspect"].astype(bool)
    out = {"run": name, "mode": mode, "cycles": int(len(t)), "ready": int(ready.sum()),
           "suspect_cycles": int(susp.sum())}
    if mode in ("match", "match_window"):
        votes = res["stay"] + res["move"]
        gate = ready & ((res["travel"] >= 0.06) | (res["turn"] >= 0.5))
        known = gate & (votes >= 15)
        frac = np.where(votes > 0, res["stay"] / np.maximum(votes, 1), np.nan)
        out.update({"gate": int(gate.sum()), "known": int(known.sum()),
                    "unknown_gated": int((gate & ~known).sum())})
        labs = [label(truth, odom, tt)[0] if k else "" for tt, k in zip(t, known)]
        labs = np.array(labs)
        for lab in ("normal", "stall", "ambiguous"):
            sel = known & (labs == lab)
            out[f"known_{lab}"] = int(sel.sum())
            out[f"suspect_{lab}"] = int((sel & susp).sum())
            # 그 주기의 표만으로 기준을 넘은 창(표 15 이상, 그대로 있음 0.8 이상).
            # match에서는 묶어 둔 처음 scan과 견준 표도 섞인다. 창마다 따로는 match_window 줄
            out[f"pass_{lab}"] = int((sel & (res["stay"] >= 0.8 * votes)).sum())
            if sel.any():
                out[f"stay_frac_{lab}_pct"] = [round(float(x), 3) for x in
                                               np.nanpercentile(frac[sel], [0, 1, 50, 99, 100])]
    ons = onsets(susp, t)
    rows = []
    for tt in ons:
        lab, T, O = label(truth, odom, tt)
        i = int(np.searchsorted(t, tt))
        j = i
        while j + 1 < len(t) and susp[j + 1]:
            j += 1
        rows.append({"t": round(tt, 2), "until": round(float(t[j]), 2),
                     "no_progress": bool(res["no_progress"][i:j + 1].any()), "label": lab, "truth_move": round(math.hypot(*T[:2]), 3),
                     "truth_turn": round(float(T[2]), 3), "odom_move": round(math.hypot(*O[:2]), 3),
                     "odom_turn": round(float(O[2]), 3), "travel": round(float(res["travel"][i]), 3),
                     "turn": round(float(res["turn"][i]), 3),
                     "stay": int(res["stay"][i]), "move": int(res["move"][i]),
                     "scan_change": round(float(res["scan_change"][i]), 4)})
    out["onsets"] = rows
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tool", required=True)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--modes", default="scan_change,match,match_window")
    ap.add_argument("runs", nargs="+", type=Path)
    a = ap.parse_args()
    rows = []
    for path in a.runs:
        z = dict(np.load(path, allow_pickle=True))
        rec = record(z)
        for mode in a.modes.split(","):
            res = run_tool(a.tool, rec, mode)
            row = summarize(path.stem, z, res, mode)
            rows.append(row)
            print(json.dumps(row, ensure_ascii=False))
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows),
                          encoding="utf-8")


if __name__ == "__main__":
    main()
