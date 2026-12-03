"""repro 결과 나누기. python3 summarize.py <out_dir>  (meta.csv, repro.csv를 읽어 summary.json, rows_line.csv를 쓴다)

판정은 보고서 11.6.1(돌리기 전에 적은 기준)을 따른다.
"""
import csv
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cleaner_fix_gz2"))
import cause as C  # noqa: E402
A = C.A

VALID_MM = 5.0     # 재현 기대 거리와 기록 기대 거리 차(검증된 표본)
OUTER_TOL = 0.02   # 광선이 닿은 점이 바깥 벽에서 이 거리 안이면 바깥 벽
FEAT_TOL = 0.03    # 기대 직선 가운데가 진열대·칸막이에서 이 거리 안
SHELF_TOL = 0.02   # 광선이 닿은 점이 진열대·칸막이 사각형에서 이 거리 안


def hit_class(r):
    if float(r["hit_dist"]) < 0:
        return "map_out"  # 지도 밖·미지 칸
    hx, hy = float(r["hit_x"]), float(r["hit_y"])
    if min(hx - A.X0, A.X1 - hx, hy - A.Y0, A.Y1 - hy) <= OUTER_TOL:
        return "outer"
    import numpy as np
    p = np.array([[hx, hy]])
    if any(A.rect_gap(p, s) <= SHELF_TOL for s in C.STUBS):
        return "stub"
    if any(A.rect_gap(p, s) <= SHELF_TOL for s in C.FREE_SHELVES):
        return "shelf"
    return "other"


def x_bin(x):
    if x < 0.704:
        return "x<0.704 (진열대 서쪽 끝 바깥)"
    if x <= 1.014:
        return "0.704~1.014 (서쪽 진열대 옆)"
    if x < 1.264:
        return "1.014~1.264 (두 진열대 사이 틈)"
    if x <= 1.574:
        return "1.264~1.574 (동쪽 진열대 옆)"
    return "x>1.574 (진열대 동쪽 끝 바깥)"


def main():
    out = Path(sys.argv[1])
    meta = {r["key"]: r for r in csv.DictReader(open(out / "meta.csv"))}
    rep = defaultdict(dict)
    for r in csv.DictReader(open(out / "repro.csv")):
        b, run, kind, idx, var = r["key"].split("|")
        rep[f"{b}|{run}|{kind}|{idx}"][var] = r
    rows = []
    for key, m in meta.items():
        for var, r in rep[key].items():
            yaw = float(m["truth_yaw"]) if var == "truth" else None
            ok = r["exp_ok"] == "1"
            row = {"key": key, "var": var, "batch": m["batch"], "run": m["run"], "kind": m["kind"], "leg": m["leg"],
                   "t": m["t"], "truth_x": round(float(m["truth_x"]), 3), "truth_y": round(float(m["truth_y"]), 3),
                   "side": m["side"], "rec_exp": round(float(m["rec_exp"]), 4), "n_dirs": int(r["n_dirs"]),
                   "exp_ok": ok, "rep_exp": round(float(r["exp_dist"]), 4) if ok else None,
                   "outer": r["outer"] == "1", "hit": hit_class(r), "hit_dist": round(float(r["hit_dist"]), 3),
                   "cand_ends_dir": r["cand_ends_dir"] == "1", "cand_all_dirs": r["cand_all_dirs"] == "1",
                   "cand_parallel_ends": r["cand_parallel_ends"] == "1"}
            row["valid"] = ok and abs(float(r["exp_dist"]) - float(m["rec_exp"])) * 1000 <= VALID_MM
            row["feature"] = None
            rows.append(row)
    # 기대 직선 가운데의 세계 좌표는 samples.csv의 자세로
    poses = {}
    for r in csv.DictReader(open(out / "samples.csv")):
        poses[r["key"]] = (float(r["x"]), float(r["y"]), float(r["yaw"]))
    repflat = {}
    for r in csv.DictReader(open(out / "repro.csv")):
        repflat[r["key"]] = r
    for row in rows:
        r = repflat[f"{row['key']}|{row['var']}"]
        if not row["exp_ok"]:
            continue
        x, y, yaw = poses[f"{row['key']}|{row['var']}"]
        mx = (float(r["exp_sx"]) + float(r["exp_ex"])) / 2
        my = (float(r["exp_sy"]) + float(r["exp_ey"])) / 2
        c, s = math.cos(yaw), math.sin(yaw)
        feat, fd = C.wall_of(x + c * mx - s * my, y + s * mx + c * my)
        row["feature"] = feat
        row["feature_dist"] = round(fd, 3)
        row["feature_kind"] = ("outer" if feat in ("S", "N", "W", "E") else
                               "stub" if feat.startswith("stub") else "shelf")
        # 11.6.1: 가장 가까운 지형과 상관없이 진열대·칸막이 사각형 어느 하나에서 FEAT_TOL 안
        import numpy as np
        mid = np.array([[x + c * mx - s * my, y + s * mx + c * my]])
        shelf_dist = min(abs(A.rect_gap(mid, r)) for r in A.SHELVES)
        row["shelf_dist"] = round(shelf_dist, 3)
        row["beside_end"] = row["outer"] and row["hit"] == "outer" and shelf_dist <= FEAT_TOL

    res = {"criteria": {"valid_mm": VALID_MM, "outer_tol": OUTER_TOL, "feat_tol": FEAT_TOL, "shelf_tol": SHELF_TOL}}
    for var in ("ctrl", "amcl", "truth"):
        for kind in ("line", "edge"):
            sel = [r for r in rows if r["var"] == var and r["kind"] == kind]
            for batch in ("1201", "1201b", "all"):
                b = [r for r in sel if batch == "all" or r["batch"] == batch]
                v = [r for r in b if r["valid"]]
                d = {"n": len(b), "exp_ok": sum(r["exp_ok"] for r in b), "valid": len(v),
                     "valid_frac": round(len(v) / len(b), 4) if b else None,
                     "outer_true_all": sum(r["outer"] for r in b),
                     "outer_true_valid": sum(r["outer"] for r in v),
                     "beside_end_valid": sum(r.get("beside_end", False) for r in v),
                     "R": round(sum(r.get("beside_end", False) for r in v) / len(v), 4) if v else None,
                     # 참고(판정에 쓰지 않음): 검증하지 않은 표본까지 모두
                     "beside_end_all": sum(r.get("beside_end", False) for r in b),
                     "exp_diff_mm_invalid": sorted(round(abs(r["rep_exp"] - r["rec_exp"]) * 1000, 1)
                                                   for r in b if r["exp_ok"] and not r["valid"]),
                     "feature_valid": dict(Counter(r.get("feature") for r in v)),
                     "leg_beside_end_valid": dict(Counter(r["leg"] for r in v if r.get("beside_end"))),
                     "cand_reject_by_feature_kind_valid": {
                         c: dict(Counter(r.get("feature_kind") for r in v if r["outer"] and not r[c]))
                         for c in ("cand_ends_dir", "cand_all_dirs", "cand_parallel_ends")},
                     "hit_valid": dict(Counter(r["hit"] for r in v)),
                     "hit_valid_outer_true": dict(Counter(r["hit"] for r in v if r["outer"])),
                     "feature_kind_valid": dict(Counter(r.get("feature_kind") for r in v)),
                     "per_run": {run: {"n": sum(r["run"] == run for r in b),
                                       "valid": sum(r["run"] == run for r in v),
                                       "outer_true_valid": sum(r["run"] == run and r["outer"] for r in v),
                                       "beside_end_valid": sum(r["run"] == run and r.get("beside_end", False)
                                                               for r in v)}
                                 for run in sorted({r["run"] for r in b})},
                     "x_bin_valid": dict(Counter(x_bin(r["truth_x"]) for r in v)),
                     "x_bin_beside_end": dict(Counter(x_bin(r["truth_x"]) for r in v if r.get("beside_end"))),
                     # 후보가 통과시키지 않을(걸러 낼) 표본 수: 검증된 표본 중 지금 isOuterWall 참인 것 가운데
                     "cand_reject_of_outer_true_valid": {
                         c: sum(r["outer"] and not r[c] for r in v)
                         for c in ("cand_ends_dir", "cand_all_dirs", "cand_parallel_ends")},
                     "cand_reject_all_outer_true": {
                         c: sum(r["outer"] and not r[c] for r in b)
                         for c in ("cand_ends_dir", "cand_all_dirs", "cand_parallel_ends")}}
                res[f"{var}|{kind}|{batch}"] = d
    (out / "summary.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    cols = ["key", "var", "batch", "run", "leg", "t", "truth_x", "truth_y", "side", "rec_exp", "rep_exp", "n_dirs",
            "exp_ok", "valid", "outer", "hit", "hit_dist", "feature", "feature_dist", "shelf_dist", "beside_end",
            "cand_ends_dir", "cand_all_dirs", "cand_parallel_ends"]
    with open(out / "rows_line.csv", "w", newline="") as f:
        w = csv.DictWriter(f, cols, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            if r["kind"] == "line":
                w.writerow(r)
    for k in ("ctrl|line|1201", "ctrl|line|1201b", "amcl|line|all", "truth|line|all", "ctrl|edge|all"):
        d = res[k]
        print(k, {x: d[x] for x in ("n", "valid", "valid_frac", "outer_true_all", "outer_true_valid",
                                    "beside_end_valid", "R", "beside_end_all", "hit_valid", "feature_valid",
                                    "per_run", "x_bin_valid", "x_bin_beside_end", "leg_beside_end_valid",
                                    "cand_reject_by_feature_kind_valid")})


if __name__ == "__main__":
    main()
