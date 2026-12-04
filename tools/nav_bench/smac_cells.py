"""Smac Lattice 1단계 판정(docs/smac_lattice_criteria_2026-12-04.md 4절).

run_cells.sh stage1이 남긴 칸 폴더(<root>/<장면>_<N|S>_<a|b>/legs/*.json)를 읽어 장면마다 G1~G5를 본다.
    python3 tools/nav_bench/smac_cells.py --root ~/gz_runs/smac_lattice_2026-12-04/stage1 --out judge
설정 파일은 results/2026-12-04/smac_lattice/gz의 corridor.yaml(f_cart, hall_cart)과 e3.yaml(e3_box)이다.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

CONFIGS = {"f_cart": "corridor.yaml", "hall_cart": "corridor.yaml", "e3_box": "e3.yaml"}
# 멈칫 감소(G3)를 요구하는 장면. e3_box는 늘지 않기만 보면 된다
SIDE_SCENES = ("f_cart", "hall_cart")
MIN_RTF = 0.95


def usable(rows):
    """실시간 비가 MIN_RTF 미만인 판은 판정에서 뺀다(rtf가 없으면 넣는다)."""
    return [r for r in rows if r.get("rtf") is None or r["rtf"] >= MIN_RTF]


def judge(scene, n_rows, s_rows):
    """한 장면의 N · S 줄(metrics.leg_metrics 결과) -> G1~G5와 근거 값."""
    n, s = usable(n_rows), usable(s_rows)
    stop = mt.welch([r["stop_s"] for r in s], [r["stop_s"] for r in n])
    time = mt.welch([r["time_s"] for r in s], [r["time_s"] for r in n])
    g3_value = stop[2]
    if scene in SIDE_SCENES:
        g3 = g3_value is not None and stop[0] < 0 and g3_value < -2
    else:
        g3 = g3_value is None or g3_value <= 2
    return {
        "scene": scene, "n_used": len(n), "s_used": len(s),
        "n_dropped": len(n_rows) - len(n), "s_dropped": len(s_rows) - len(s),
        "G1_contact": all(r["collisions"] == 0 for r in s),
        "G2_success": len(s) == 10 and all(r["ok"] for r in s),
        "G3_stop": g3, "stop_diff_s": stop[0], "stop_z": g3_value,
        "G4_blocked": sum(r["blocked"] for r in s) <= sum(r["blocked"] for r in n),
        "G5_time": time[2] is None or time[2] <= 2, "time_diff_s": time[0], "time_z": time[2],
    }


def verdict(results):
    """장면 판정 목록 -> '1단계 통과' / 'S 멈춤' / '효과 없음'."""
    if any(not (r["G1_contact"] and r["G2_success"]) for r in results):
        return "S 멈춤"
    if (all(r["G4_blocked"] and r["G5_time"] for r in results)
            and all(r["G3_stop"] for r in results if r["scene"] not in SIDE_SCENES)
            and any(r["G3_stop"] for r in results if r["scene"] in SIDE_SCENES)):
        return "1단계 통과"
    return "효과 없음"


def load_cells(root: Path, config_dir: Path):
    body, statics = mt.footprint(), mt.arena_rects()
    rows = {}
    for scene, name in CONFIGS.items():
        cfg = mv.load(str(config_dir / name))
        for planner in ("N", "S"):
            for half in ("a", "b"):
                for path in sorted((root / f"{scene}_{planner}_{half}" / "legs").glob("*.json")):
                    rec = json.loads(path.read_text(encoding="utf-8"))
                    row = mt.leg_metrics(rec, cfg, body, statics)
                    rows.setdefault((scene, planner), []).append({**row, "cell": half})
    return rows


def main(argv=None):
    here = Path(__file__).resolve().parents[2] / "results" / "2026-12-04" / "smac_lattice" / "gz"
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--config-dir", default=str(here))
    ap.add_argument("--out", required=True)
    args = ap.parse_args(argv)
    rows = load_cells(Path(args.root), Path(args.config_dir))
    results = [judge(scene, rows.get((scene, "N"), []), rows.get((scene, "S"), []))
               for scene in CONFIGS]
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    flat = [{"scene": k[0], "planner": k[1], **r} for k, v in rows.items() for r in v]
    if flat:
        with open(out / "legs.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(flat[0]))
            w.writeheader()
            w.writerows(flat)
    final = verdict(results)
    (out / "judge.json").write_text(json.dumps({"verdict": final, "scenes": results}, indent=1,
                                               ensure_ascii=False), encoding="utf-8")
    for r in results:
        print(r)
    print("판정:", final)
    return 0


if __name__ == "__main__":
    main()
