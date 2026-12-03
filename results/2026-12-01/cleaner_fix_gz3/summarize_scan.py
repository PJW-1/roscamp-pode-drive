"""기준 3 원인 재현(실제 scan·TF 길) 나누기. python3 summarize_scan.py <out_dir>
scan_meta.csv(extract.py --scan)와 scan_repro.csv(repro_scan)를 읽어 scan_summary.json, scan_rows_c3.csv를 쓴다.
판정은 보고서 11.7.1(= 11.6.1의 검증·R 정의, 자세·점만 실제 TF·scan)."""
import csv
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cleaner_c3_repro"))
sys.path.insert(0, str(HERE.parent / "cleaner_fix_gz2"))
import cause as C  # noqa: E402
from summarize import FEAT_TOL, VALID_MM, x_bin  # noqa: E402

A = C.A
OUTER_TOL = 0.02
SHELF_TOL = 0.02


def hit_class(hd, hx, hy):
    if hd < 0:
        return "map_out"
    if min(hx - A.X0, A.X1 - hx, hy - A.Y0, A.Y1 - hy) <= OUTER_TOL:
        return "outer"
    p = np.array([[hx, hy]])
    if any(A.rect_gap(p, s) <= SHELF_TOL for s in C.STUBS):
        return "stub"
    if any(A.rect_gap(p, s) <= SHELF_TOL for s in C.FREE_SHELVES):
        return "shelf"
    return "other"


def side_info(r, p, m):
    """한 쪽(p = 'L' 또는 'R')의 재현 값."""
    f = lambda c: float(r[f"{p}_{c}"])  # noqa: E731
    d = {"meas_ok": r[f"{p}_meas_ok"] == "1", "exp_ok": r[f"{p}_exp_ok"] == "1", "pre": r[f"{p}_pre_valid"] == "1",
         "rn": r[f"{p}_ray_n"] == "1", "rs": r[f"{p}_ray_s"] == "1", "re": r[f"{p}_ray_e"] == "1",
         "meas": f("meas_dist"), "exp": f("exp_dist")}
    d["old"] = d["pre"] and d["rn"]
    d["new"] = d["old"] and d["rs"] and d["re"]
    d["hit"] = hit_class(f("hit_dist"), f("hit_x"), f("hit_y")) if d["exp_ok"] else None
    if d["exp_ok"]:
        x, y, yaw = float(m["tf_x"]), float(m["tf_y"]), float(m["tf_yaw"])
        mx, my = (f("exp_sx") + f("exp_ex")) / 2, (f("exp_sy") + f("exp_ey")) / 2
        c, s = math.cos(yaw), math.sin(yaw)
        mid = np.array([[x + c * mx - s * my, y + s * mx + c * my]])
        d["shelf_dist"] = min(abs(A.rect_gap(mid, q)) for q in A.SHELVES)
        d["feature"] = C.wall_of(mid[0, 0], mid[0, 1])[0]
    return d


def main():
    out = Path(sys.argv[1])
    meta = {r["key"]: r for r in csv.DictReader(open(out / "scan_meta.csv"))}
    rep = {r["key"]: r for r in csv.DictReader(open(out / "scan_repro.csv"))}
    res = {"criteria": {"valid_mm": VALID_MM, "feat_tol": FEAT_TOL, "outer_tol": OUTER_TOL}, "runs": {}}
    c3rows, verify = [], defaultdict(Counter)
    flips = defaultdict(Counter)
    for key, m in meta.items():
        r = rep.get(key)
        run, kind = m["run"], m["kind"]
        if r is None:
            # 재현하지 못한 표본(TF·scan 없음): 판정 표본이면 검증 안 된 것으로 센다
            if m["c3"] == "1":
                c3rows.append({"key": key, "batch": m["batch"], "run": run, "leg": m["leg"], "t": m["t"],
                               "side": int(m["side"]), "rec_exp": round(float(m["rec_exp"]), 4),
                               "exp_ok": False, "valid": False, "outer": False, "ray_s": False, "ray_e": False,
                               "beside_end": False, "no_repro": True})
            if m["wall_seen"] == "1":
                group = "line_far" if m["far"] == "1" else kind
                verify[f"{run}|{group}"]["n"] += 1
            continue
        sides = {1: side_info(r, "L", m), -1: side_info(r, "R", m)}
        # 재현이 맞는지: 기록이 wall_seen 참인 표본에서 이 빌드의 measureWall이 같은 쪽·같은 거리(5 mm)인가
        if m["wall_seen"] == "1":
            ok = (r["W_valid"] == "1" and int(r["W_side"]) == int(m["side"])
                  and abs(float(r["W_meas"]) - float(m["rec_meas"])) * 1000 <= VALID_MM
                  and abs(float(r["W_exp"]) - float(m["rec_exp"])) * 1000 <= VALID_MM)
            group = "line_far" if m["far"] == "1" else kind
            verify[f"{run}|{group}"]["n"] += 1
            verify[f"{run}|{group}"]["match"] += ok
        # 먼 줄: 고치기 전 판정(법선 광선 하나)이면 참, 고친 뒤(세 광선)이면 거짓인 표본과 그 꼴
        if m["far"] == "1":
            fl = flips[run]
            fl["far"] += 1
            old = [s for s, d in sides.items() if d["old"]]
            new = [s for s, d in sides.items() if d["new"]]
            fl["old_valid"] += bool(old)
            fl["new_valid"] += bool(new)
            if old and not new:
                fl["blocked"] += 1
                for s in old:
                    d = sides[s]
                    why = ("start" if not d["rs"] else "") + ("+" if not d["rs"] and not d["re"] else "") + \
                          ("end" if not d["re"] else "")
                    fl[f"blocked_by_{why}"] += 1
                    fl["blocked_shelf_within_3cm"] += d.get("shelf_dist", 9) <= FEAT_TOL
                    fl[f"blocked_x {x_bin(float(m['truth_x']))}"] += 1
        # 11.6.1 판정 표본(c3)
        if m["c3"] == "1":
            s = int(m["side"])
            d = sides.get(s)
            row = {"key": key, "batch": m["batch"], "run": run, "leg": m["leg"], "t": m["t"], "truth_x": round(float(m["truth_x"]), 3),
                   "truth_y": round(float(m["truth_y"]), 3), "side": s, "rec_exp": round(float(m["rec_exp"]), 4)}
            if d is None:
                row.update(exp_ok=False, valid=False)
            else:
                row.update(exp_ok=d["exp_ok"], rep_exp=round(d["exp"], 4) if d["exp_ok"] else None,
                           outer=d["rn"], ray_s=d["rs"], ray_e=d["re"], hit=d["hit"],
                           shelf_dist=round(d.get("shelf_dist", 9), 3), feature=d.get("feature"))
                row["valid"] = d["exp_ok"] and abs(d["exp"] - float(m["rec_exp"])) * 1000 <= VALID_MM
                row["beside_end"] = d["rn"] and d["hit"] == "outer" and d.get("shelf_dist", 9) <= FEAT_TOL
            c3rows.append(row)
    # 11.6.1 판정은 묶음마다 따로 낸다
    res["c3"] = {}
    for batch in sorted({r["batch"] for r in c3rows}):
        b = [r for r in c3rows if r["batch"] == batch]
        v = [r for r in b if r["valid"]]
        res["c3"][batch] = {
            "n": len(b), "no_repro": sum(r.get("no_repro", False) for r in b), "valid": len(v),
            "valid_frac": round(len(v) / len(b), 4) if b else None,
            "outer_true_valid": sum(r["outer"] for r in v),
            "beside_end_valid": sum(r["beside_end"] for r in v),
            "R": round(sum(r["beside_end"] for r in v) / len(v), 4) if v else None,
            "per_run": dict(Counter(r["run"] for r in b)),
            "feature_valid": dict(Counter(r.get("feature") for r in v)),
            "hit_valid": dict(Counter(r.get("hit") for r in v)),
            "rays_valid": dict(Counter(f"n{int(r['outer'])}s{int(r['ray_s'])}e{int(r['ray_e'])}" for r in v))}
    res["verify_wall_seen"] = {k: {**c, "frac": round(c["match"] / c["n"], 4) if c["n"] else None}
                               for k, c in sorted(verify.items())}
    tot = Counter()
    for c in verify.values():
        tot.update(c)
    res["verify_wall_seen_all"] = {**tot, "frac": round(tot["match"] / tot["n"], 4) if tot["n"] else None}
    res["far_line_flips"] = {k: dict(c) for k, c in sorted(flips.items())}
    allf = Counter()
    for c in flips.values():
        allf.update(c)
    res["far_line_flips_all"] = dict(allf)
    (out / "scan_summary.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    cols = ["key", "batch", "run", "leg", "t", "truth_x", "truth_y", "side", "rec_exp", "rep_exp", "exp_ok", "valid", "outer",
            "ray_s", "ray_e", "hit", "shelf_dist", "feature", "beside_end", "no_repro"]
    with open(out / "scan_rows_c3.csv", "w", newline="") as f:
        w = csv.DictWriter(f, cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(c3rows)
    print(json.dumps({k: res[k] for k in ("c3", "verify_wall_seen_all", "far_line_flips_all")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
