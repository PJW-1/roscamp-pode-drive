"""Smac padding 판정(docs/smac_padding_criteria_2026-12-04.md 4 · 5절).

run_pad_cells.sh가 남긴 칸 폴더(<root>/<장면>_<N|S>_<a|b|c1..>/legs/)를 읽는다.
    python3 tools/nav_bench/smac_pad_cells.py judge --root <stage> --out <stage>/judge
    python3 tools/nav_bench/smac_pad_cells.py count --root <stage> --scene f_cart --planner S
장애물 장면 셋은 1단계 G1~G5(smac_cells.judge)를 그대로 쓰고, 되돌아가기(B1)와 도킹 장면 둘(D1~D3)을 더한다.
"""
import argparse
import csv
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
import smac_cells as sc  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
STAGE1_GZ = REPO / "results" / "2026-12-04" / "smac_lattice" / "gz"
PAD_GZ = REPO / "results" / "2026-12-04" / "smac_padding" / "gz"
OBSTACLE = {"f_cart": STAGE1_GZ / "corridor.yaml", "hall_cart": STAGE1_GZ / "corridor.yaml",
            "e3_box": STAGE1_GZ / "e3.yaml"}
DOCK = {"e2_dock": PAD_GZ / "e2_dock.yaml", "e3_dock": PAD_GZ / "e3_dock.yaml"}
SCENES = {**OBSTACLE, **DOCK}
RUNS = sc.RUNS
MIN_RTF = sc.MIN_RTF
# Nav2 general_goal_checker(nav2_params.yaml): 끝 자세 허용치
GOAL_XY_M = 0.05
GOAL_YAW_DEG = 6.875  # 0.12 rad
CELL = re.compile(r"^(?P<scene>.+)_(?P<planner>[NS])_(?P<tag>a|b|c\d+)$")


def tag_key(tag):
    """칸 순서: a, b, c1, c2, ..."""
    return (0, tag) if tag in ("a", "b") else (1, int(tag[1:]))


def first_valid(rows):
    """판 수 · 평균용: 유효 판(rtf 확인 MIN_RTF 이상)은 칸 순서대로 처음 RUNS판만 남긴다.
    무효 판은 모두 남긴다. 접촉 · 실패는 이것과 따로 모든 판에서 본다(judge_scene)."""
    out, seen = [], 0
    for r in rows:
        valid = r.get("rtf") is not None and r["rtf"] >= MIN_RTF
        if valid:
            seen += 1
            if seen > RUNS:
                continue
        out.append(r)
    return out


def back_failures(backs):
    """되돌아가기 시도 중 SUCCEEDED가 아닌 것의 수."""
    return sum(1 for b in backs if b["status"] != "SUCCEEDED")


def back_check(rows, backs):
    """B1: 실패가 있으면 False, 되돌아가기 기록이 없는 판이 있으면 None, 아니면 True."""
    if back_failures(backs):
        return False
    done = {(b.get("cell"), b.get("repeat")) for b in backs}
    return all((r.get("cell"), r.get("repeat")) in done for r in rows) or None


def out_of_goal(r):
    return (r["end_err_m"] is None or r["end_err_m"] > GOAL_XY_M
            or r["end_yaw_err_deg"] is None or r["end_yaw_err_deg"] > GOAL_YAW_DEG)


def judge_dock(scene, n_rows, s_rows):
    """도킹 장면: G1 접촉, D1 도착(G2와 같은 규칙), D2 허용치 밖 판 수, D3 끝 자세 정밀도."""
    n, s = sc.usable(first_valid(n_rows)), sc.usable(first_valid(s_rows))
    posed = all(r["end_err_m"] is not None and r["end_yaw_err_deg"] is not None for r in n + s)
    enough = len(n) == RUNS and len(s) == RUNS and posed
    all_ok = all(r["ok"] for r in s_rows)
    xy_diff = xy_z = yaw_diff = yaw_z = None
    if posed:
        xy_diff, xy_z = sc.compare([r["end_err_m"] for r in s], [r["end_err_m"] for r in n])
        yaw_diff, yaw_z = sc.compare([r["end_yaw_err_deg"] for r in s],
                                     [r["end_yaw_err_deg"] for r in n])
    n_out, s_out = sum(map(out_of_goal, n_rows)), sum(map(out_of_goal, s_rows))
    return {
        "scene": scene, "n_used": len(n), "s_used": len(s), "enough": enough,
        "n_dropped": len(n_rows) - len(n), "s_dropped": len(s_rows) - len(s),
        "G1_contact": all(r["collisions"] == 0 for r in s_rows),
        "D1_arrive": all_ok if enough or not all_ok else None,
        "D2_in_tolerance": (s_out <= n_out) if enough else None,
        "n_out_of_goal": n_out, "s_out_of_goal": s_out,
        "D3_precision": (xy_z <= 2 and yaw_z <= 2) if enough else None,
        "end_xy_diff_m": xy_diff, "end_xy_z": xy_z,
        "end_yaw_diff_deg": yaw_diff, "end_yaw_z": yaw_z,
    }


def judge_scene(scene, n_rows, s_rows, n_backs, s_backs):
    if scene in DOCK:
        r = judge_dock(scene, n_rows, s_rows)
    else:
        r = sc.judge(scene, first_valid(n_rows), first_valid(s_rows))
        # 접촉 · 실패는 RUNS판을 넘는 유효 판까지 모든 판에서 본다
        r["G1_contact"] = all(x["collisions"] == 0 for x in s_rows)
        if not all(x["ok"] for x in s_rows):
            r["G2_success"] = False
    r.update({"B1_back": back_check(s_rows, s_backs),
              "n_back_fails": back_failures(n_backs), "s_back_fails": back_failures(s_backs),
              "s_backs": len(s_backs)})
    return r


def stops_s(r):
    """S의 어느 판에든 접촉 · 실패 · 되돌아가기 실패가 있으면 참."""
    return (not r["G1_contact"] or r.get("G2_success") is False or r.get("D1_arrive") is False
            or r["B1_back"] is False)


def passes(r):
    if r["scene"] in DOCK:
        return bool(r["D2_in_tolerance"] and r["D3_precision"])
    ok = r["G4_blocked"] and r["G5_time"]
    if r["scene"] not in sc.SIDE_SCENES:
        ok = ok and r["G3_stop"]
    return bool(ok)


def verdict(results):
    """'S 멈춤' / '판정 못 함' / '통과' / '통과 못 함'."""
    if any(stops_s(r) for r in results):
        return "S 멈춤"
    if any(not r["enough"] or r["B1_back"] is None for r in results):
        return "판정 못 함"
    if (all(passes(r) for r in results)
            and any(r["G3_stop"] for r in results if r["scene"] in sc.SIDE_SCENES)):
        return "통과"
    return "통과 못 함"


def cells(root: Path):
    """(장면, 계획기) -> 칸 폴더 목록(칸 순서)."""
    found = {}
    for d in sorted(p for p in root.iterdir() if p.is_dir()) if root.is_dir() else []:
        m = CELL.match(d.name)
        if m and m["scene"] in SCENES:
            found.setdefault((m["scene"], m["planner"]), []).append((tag_key(m["tag"]), d))
    return {k: [d for _, d in sorted(v)] for k, v in found.items()}


def load(root: Path):
    body, statics = mt.footprint(), mt.arena_rects()
    configs = {scene: mv.load(str(path)) for scene, path in SCENES.items()}
    rows, backs = {}, {}
    for (scene, planner), dirs in cells(root).items():
        for d in dirs:
            for path in sorted((d / "legs").glob("*.json"), key=lambda p: p.stem):
                rec = json.loads(path.read_text(encoding="utf-8"))
                row = mt.leg_metrics(rec, configs[scene], body, statics)
                rows.setdefault((scene, planner), []).append({**row, "cell": d.name})
            log = d / "legs" / "backs.jsonl"
            lines = log.read_text(encoding="utf-8").splitlines() if log.is_file() else []
            backs.setdefault((scene, planner), []).extend(
                {**json.loads(x), "cell": d.name} for x in lines if x)
    return rows, backs


def count_valid(root: Path, scene: str, planner: str) -> int:
    rows, _ = load(root)
    return len(sc.usable(rows.get((scene, planner), [])))


def judge_root(root: Path):
    rows, backs = load(root)
    results = [judge_scene(scene, rows.get((scene, "N"), []), rows.get((scene, "S"), []),
                           backs.get((scene, "N"), []), backs.get((scene, "S"), []))
               for scene in SCENES]
    return rows, results, verdict(results)


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    j = sub.add_parser("judge")
    j.add_argument("--root", required=True)
    j.add_argument("--out", required=True)
    c = sub.add_parser("count", help="유효 판 수(rtf 확인 MIN_RTF 이상)를 찍는다")
    c.add_argument("--root", required=True)
    c.add_argument("--scene", required=True, choices=sorted(SCENES))
    c.add_argument("--planner", required=True, choices=["N", "S"])
    args = ap.parse_args(argv)
    if args.cmd == "count":
        print(count_valid(Path(args.root), args.scene, args.planner))
        return 0
    rows, results, final = judge_root(Path(args.root))
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    flat = [{"scene": k[0], "planner": k[1], **r} for k, v in rows.items() for r in v]
    if flat:
        with open(out / "legs.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(flat[0]))
            w.writeheader()
            w.writerows(flat)
    (out / "judge.json").write_text(json.dumps({"verdict": final, "scenes": results}, indent=1,
                                               ensure_ascii=False), encoding="utf-8")
    for r in results:
        print(r)
    print("판정:", final)
    return 0


if __name__ == "__main__":
    sys.exit(main())
