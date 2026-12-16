#!/usr/bin/env python3
"""B2 판정(README의 판 전 기준): python3 summarize.py <판 폴더...> > summary.md"""
import json
import math
import sys
from pathlib import Path

# (구간, 값 이름, 허용) — README 기준 2
ITEMS = [
    ("straight", "truth.fwd", 0.01), ("straight", "truth.side", 0.01), ("straight", "truth.turn_deg", 0.5),
    ("straight", "odom_pos_err", 0.005), ("straight", "plateau_v", 0.0024),
    ("arc", "truth.fwd", 0.01), ("arc", "truth.side", 0.01), ("arc", "odom_pos_err", 0.01),
    ("arc", "odom_turn_err_deg", 1.0), ("arc", "arc_radius", 0.005), ("arc", "plateau_v", 0.0024),
    ("arc", "plateau_w", 0.016),
    ("rot_slow", "truth.turn_deg", 2.0), ("rot_slow", "odom_turn_err_deg", 1.0), ("rot_slow", "plateau_w", 0.02),
    ("rot_slow", "truth.fwd", 0.01), ("rot_slow", "truth.side", 0.01),
    ("rot_fast", "truth.turn_deg", 3.0), ("rot_fast", "odom_turn_err_deg", 1.5), ("rot_fast", "plateau_w", 0.04),
    ("rot_fast", "truth.fwd", 0.01), ("rot_fast", "truth.side", 0.01),
]


def get(seg, key):
    v = seg
    for k in key.split("."):
        v = v[k]
    return v


def shape_ok(shape, wheels):
    """기준 1: 바퀴 충돌 모양."""
    notes, ok, outer = [], True, []
    for name, shapes in wheels.items():
        cyl = [s for s in shapes if s["type"] == "cylinder"]
        if any(s["type"] != "cylinder" for s in shapes):
            ok = False; notes.append(f"{name}: not only cylinders {shapes}")
        disc = [s for s in cyl if abs(s["radius"] - 0.028) < 1e-6 and abs(s["length"] - 0.0015) < 1e-6
                and abs((s["y_in"] + s["y_out"]) / 2 - 0.04805) < 0.0005]
        ring = [s for s in cyl if abs(s["radius"] - 0.026) < 1e-6 and abs(s["y_in"] - 0.04805) < 0.0005
                and abs(s["y_out"] - 0.056) < 0.0005]
        want = 2 if shape == "real" else 1
        if len(disc) != 1 or len(cyl) != want or (shape == "real" and len(ring) != 1):
            ok = False; notes.append(f"{name}: {cyl}")
        outer.append(max(s["y_out"] for s in shapes))
    width = sum(outer)
    if shape == "real" and abs(width - 0.112) > 0.001:
        ok = False
    return ok, width, notes


def main():
    runs = []
    for d in sys.argv[1:]:
        p = Path(d) / "probe.json"
        shape = Path(d).name.rsplit("_", 1)[-1]
        r = json.loads(p.read_text()) if p.exists() else {"ready": False}
        valid = r.get("ready") and r.get("rtf", 0) >= 0.9 and {s["name"] for s in r.get("segments", [])} >= {
            "straight", "arc", "rot_slow", "rot_fast"}
        runs.append((Path(d).name, shape, r, bool(valid)))
    print("| 판 | 모양 | 유효 | RTF | 기준 1 모양 | 바퀴 포함 폭 m |\n|---|---|---|---|---|---|")
    g1 = True
    for name, shape, r, valid in runs:
        ok, width, notes = shape_ok(shape, r["wheels"]) if r.get("wheels") else (False, float("nan"), ["no wheels"])
        g1 &= ok or not valid
        print(f"| {name} | {shape} | {'예' if valid else '아니오'} | {r.get('rtf', float('nan')):.3f} | "
              f"{'맞음' if ok else '틀림 ' + '; '.join(notes)} | {width:.4f} |")
    good = {s: [r for _, sh, r, v in runs if v and sh == s] for s in ("real", "disc")}
    print()
    if len(good["real"]) < 2 or len(good["disc"]) < 2:
        print(f"유효한 판이 모자란다(real {len(good['real'])}, disc {len(good['disc'])}): 판정 못 함")
        return
    print("| 구간 | 값 | real 판들 | disc 판들 | 평균 차 | 허용 | disc 두 판 차의 2배 | 같음 |\n|---|---|---|---|---|---|---|---|")
    g2 = True
    for seg, key, tol in ITEMS:
        vals = {}
        for s in ("real", "disc"):
            vals[s] = [get(next(x for x in r["segments"] if x["name"] == seg), key) for r in good[s]]
        mean = {s: sum(v) / len(v) for s, v in vals.items()}
        diff = mean["real"] - mean["disc"]
        noise = 2 * (max(vals["disc"]) - min(vals["disc"]))
        same = abs(diff) <= tol or abs(diff) <= noise
        g2 &= same
        fmt = lambda xs: " / ".join(f"{x:.4f}" for x in xs)
        print(f"| {seg} | {key} | {fmt(vals['real'])} | {fmt(vals['disc'])} | {diff:+.4f} | {tol} | {noise:.4f} | "
              f"{'예' if same else '**아니오**'} |")
    print(f"\n기준 1(모양) {'통과' if g1 else '불합격'}, 기준 2(disc와 같음) {'통과' if g2 else '불합격'} → "
          f"**{'합격' if g1 and g2 else '불합격'}**")


if __name__ == "__main__":
    main()
