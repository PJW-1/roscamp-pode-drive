"""헤드리스 판정(기준: docs/cleaner_simplify_criteria_2026-12-09.md 1절).

    python3 headless_judge.py keep main.json keep.json --md out.md   # H-A 규칙 2
    python3 headless_judge.py box main.json box.json --md out.md     # H-B 규칙 1

입력은 tools/cleaner_defer_sweep.py --json 출력 두 개(main 칸, 시험 칸). 배치(v7, d2)마다
fleet 판만 seed로 짝지어 본다(main은 시험 칸의 seed만 쓴다). 배치 v7 · d2마다 seed 1~N
(keep 40, box 20)이 하나도 빠지지 않아야 한다. --early는 H-A 일찍 멈춤(seed 1~10, KA1만).
끝 코드: 0 합격, 4 불합격, 2 입력 오류.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

LIMIT_S = 900.0
LAYOUTS = ("v7", "d2")
EXPECT = {"keep": 40, "box": 20}  # 기준 문서 1절의 seed 수
EARLY_SEEDS = 10


def fleet_runs(path: Path) -> dict:
    """{(배치, seed): 판}. 청소 로봇이 든 fleet 판만."""
    runs = json.loads(path.read_text(encoding="utf-8"))["runs"]
    return {(r["layout"], r["seed"]): r for r in runs if r["kind"] == "fleet"}


def event(r, code) -> int:
    return int(r.get("clean_yield_events", {}).get(code, 0))


def hit_limit(r) -> bool:
    return r.get("stalled_at") is None and r["t_end"] >= LIMIT_S - 0.5


def mean(values):
    values = [v for v in values if v is not None]
    return sum(values) / len(values) if values else None


def facts(rs: list) -> dict:
    gaps = [r["min_gap"] for r in rs if r.get("min_gap") is not None]
    return {
        "runs": len(rs),
        "violations_cleaner": sum(r.get("violations_cleaner", 0) for r in rs),
        "min_gap": min(gaps) if gaps else None,
        "stalled": sum(r.get("stalled_at") is not None for r in rs),
        "limit": sum(hit_limit(r) for r in rs),
        "orders_done": sum(r.get("orders_end") is not None for r in rs),
        "home": sum(event(r, "CLEAN_HOME") for r in rs),
        "stuck": sum(event(r, "CLEAN_STUCK") for r in rs),
        "laps_done": sum(r.get("lap_s") is not None for r in rs),
        "lap_s": mean(r.get("lap_s") for r in rs),
        "covered": mean(r.get("covered_planned") for r in rs),
        "keep_line": sum(event(r, "CLEAN_KEEP_LINE") for r in rs),
        "hold": sum(event(r, "CLEAN_HOLD") for r in rs),
        "deadlock": sum(event(r, "CLEAN_DEADLOCK") for r in rs),
        "uncleaned": sum(event(r, "CLEAN_LINE_UNCLEANED") for r in rs),
        "box_backup": sum(event(r, "CLEAN_BOX_BACKUP") for r in rs),
    }


def judge_keep(base: list, test: list) -> list:
    """H-A: (항목, 합격, 설명) 목록."""
    b, t = facts(base), facts(test)
    out = [("KA1 위반", t["violations_cleaner"] <= b["violations_cleaner"],
            f"{t['violations_cleaner']} vs main {b['violations_cleaner']}")]
    if b["min_gap"] is None or t["min_gap"] is None:
        out.append(("KA1 최소 거리", t["min_gap"] is None and b["min_gap"] is None,
                    f"{t['min_gap']} vs main {b['min_gap']}"))
    else:
        out.append(("KA1 최소 거리", t["min_gap"] >= b["min_gap"] - 0.01,
                    f"{t['min_gap']:.4f} vs main {b['min_gap']:.4f} - 0.01"))
    out.append(("KA2 서로 막힘", t["stalled"] <= b["stalled"],
                f"{t['stalled']} vs main {b['stalled']}"))
    out.append(("KA2 900 s", t["limit"] <= b["limit"], f"{t['limit']} vs main {b['limit']}"))
    out.append(("KA3 주문 끝낸 판", t["orders_done"] >= b["orders_done"],
                f"{t['orders_done']} vs main {b['orders_done']}"))
    pairs = [(x["orders_end"], y["orders_end"]) for x, y in zip(base, test, strict=True)
             if x.get("orders_end") is not None and y.get("orders_end") is not None]
    if pairs:
        mb, mt = mean(p[0] for p in pairs), mean(p[1] for p in pairs)
        out.append(("KA3 주문 끝 시각", mt <= mb + 10.0, f"{mt:.1f} vs main {mb:.1f} + 10 s"))
    else:
        out.append(("KA3 주문 끝 시각", False, "둘 다 끝낸 판 없음"))
    out.append(("KA4 집으로", t["home"] < b["home"], f"{t['home']} vs main {b['home']} (적어야 함)"))
    out.append(("KA4 STUCK", t["stuck"] <= b["stuck"], f"{t['stuck']} vs main {b['stuck']}"))
    return out


def judge_box(base: list, test: list) -> list:
    """H-B: (항목, 합격, 설명) 목록."""
    b, t = facts(base), facts(test)
    out = []
    for key, name in (("violations_cleaner", "위반"), ("stalled", "서로 막힘"), ("limit", "900 s"),
                      ("stuck", "STUCK")):
        out.append((f"HB {name}", t[key] <= b[key], f"{t[key]} vs main {b[key]}"))
    out.append(("HB 주문 끝낸 판", t["orders_done"] >= b["orders_done"],
                f"{t['orders_done']} vs main {b['orders_done']}"))
    if b["covered"] is None or t["covered"] is None:
        out.append(("HB 덮음", False, f"{t['covered']} vs main {b['covered']}"))
    else:
        out.append(("HB 덮음", t["covered"] >= b["covered"] - 0.02,
                    f"{t['covered']:.4f} vs main {b['covered']:.4f} - 0.02"))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("mode", choices=("keep", "box"))
    ap.add_argument("main_json", type=Path)
    ap.add_argument("test_json", type=Path, nargs="+", help="시험 칸 json(seed를 나눠 돈 여러 개)")
    ap.add_argument("--seeds", type=int,
                    help="배치마다 seed 1~N이 다 있어야 한다(기본 keep 40, box 20, --early 10)")
    ap.add_argument("--layouts", default=",".join(LAYOUTS), help="있어야 할 배치(쉼표)")
    ap.add_argument("--early", action="store_true",
                    help="H-A 일찍 멈춤: seed 1~10의 KA1만 본다")
    ap.add_argument("--md", type=Path)
    args = ap.parse_args(argv)
    if args.early and args.mode != "keep":
        print("--early는 keep에만 쓴다", file=sys.stderr)
        return 2
    seeds = args.seeds or (EARLY_SEEDS if args.early else EXPECT[args.mode])
    want = {(layout, seed) for layout in args.layouts.split(",") for seed in range(1, seeds + 1)}
    base, test = fleet_runs(args.main_json), {}
    for path in args.test_json:
        runs = fleet_runs(path)
        if set(runs) & set(test):
            print(f"{path.name}: 같은 (배치, seed)가 두 번 있음", file=sys.stderr)
            return 2
        test.update(runs)
    if set(test) != want or not want <= set(base):
        print(f"(배치, seed)가 기준과 다름: 기준 {len(want)}판, 시험 {len(test)}판, "
              f"빠짐 시험 {sorted(want - set(test))} main {sorted(want - set(base))}, "
              f"남음 {sorted(set(test) - want)}", file=sys.stderr)
        return 2
    # main 판은 시험 칸과 같은 (배치, seed)만 쓴다
    base = {k: base[k] for k in test}
    if args.early:
        def judge(b, t):
            return [x for x in judge_keep(b, t) if x[0].startswith("KA1")]
    else:
        judge = judge_keep if args.mode == "keep" else judge_box
    names = " + ".join(p.name for p in args.test_json)
    head = (f"# 헤드리스 판정 {args.mode}{' 일찍 멈춤(KA1)' if args.early else ''}: "
            f"{names} 대 {args.main_json.name}")
    lines, ok_all = [head, ""], True
    for layout in sorted({k[0] for k in base}):
        keys = sorted(k for k in base if k[0] == layout)
        b, t = [base[k] for k in keys], [test[k] for k in keys]
        items = judge(b, t)
        ok = all(x[1] for x in items)
        ok_all &= ok
        lines += [f"## {layout} (seed {keys[0][1]}~{keys[-1][1]}, {len(keys)}판): "
                  f"{'합격' if ok else '불합격'}", "", "| 항목 | 판정 | 값 |", "|---|---|---|"]
        lines += [f"| {name} | {'통과' if good else '불합격'} | {why} |" for name, good, why in items]
        fb, ft = facts(b), facts(t)
        lines += ["", "| 사실 | main | 시험 |", "|---|---|---|"]
        lines += [f"| {key} | {fb[key]} | {ft[key]} |" for key in fb]
        lines.append("")
    lines.append(f"종합: {'합격' if ok_all else '불합격'}")
    text = "\n".join(lines)
    print(text)
    if args.md:
        args.md.write_text(text + "\n", encoding="utf-8")
    return 0 if ok_all else 4


if __name__ == "__main__":
    sys.exit(main())
