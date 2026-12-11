#!/usr/bin/env python3
"""좁은 틈 costmap 회귀 판 요약(2026-12-11): 네 장면의 판정 JSON을 읽어 마크다운 표 하나로 낸다.

    python3 summary.py <판 폴더 R>      # 표를 찍는다(run_all.sh는 R/summary.md로 받는다)

읽는 파일(장면 실행기가 쓴다):
  R/g4/judge.jsonl                 판마다 judge_gz.py 한 줄
  R/h4/judge.jsonl                 판마다 h4_judge.py 한 줄 + 종합 한 줄(summary: true)
  R/lap/analysis_lap_main.jsonl    판마다 rs_judge.py 한 줄({"facts", "verdict", "checks"})
  R/cart/judge.jsonl               판마다 gz_summary.py 한 줄 + 칸 판정 한 줄(summary: true)
표의 '기존 값' 열은 비교용으로 적어 둔 앞 판 값이다(판정에 쓰지 않는다).
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

BASELINE = {
    "g4": "12-10 1판 PASS(8/8, 222.2 s, RTF 1.0, min_gap 0.207 m; "
          "results/2026-12-10/team_dev_sync/g4/verdict.txt), 12-08 224.6 s",
    "h4": "12-02 켬 끝까지 3판(2 · 4 · 6_on; results/2026-12-02/cleaner_h4/remeasure/gz/table_h4.md): "
          "출고 8 · 8 · 8, STUCK 0, 만남 0/3, Q2 뒤 35 s 틈 0.198 · 0.110 · 0.142 m(엇갈림 0), "
          "청소 O_IN 88.2 + 83.3 + 86.8 = 258.3 s, 벽 · 진열대 0.024 · 0.020 · 0.024 m, 기록 끝 332 · 306 · 301 s",
    "lap": "12-10 lap_main 3판 모두 pass, 참 덮음 평균 0.8960(lap_off 0.8941; origin/feat/rotate-safe-2026-12-10 "
           "results/2026-12-10/rotate_safe_gz/runs1/analysis_lap_*.jsonl)",
    "cart": "lattice_gz4 e3q2_cart_side RPP + NavFn(2.5 cm) 5판: 성공 5, 몸 최소 4.6 cm, 구간 12.9 s "
            "(origin/feat/lattice-hall-2026-12-09 results/2026-12-10/lattice_gz4/summary.md)",
}
NAMES = {"g4": "운반 왕복 G4", "h4": "H4 장면", "lap": "청소 한 바퀴(lap main)", "cart": "옆면 카트 RPP + NavFn"}


def lines(path: Path) -> list[dict]:
    if not path.exists():
        return []
    return [json.loads(t) for t in path.read_text(encoding="utf-8").splitlines() if t.strip()]


def f(v, d=3):
    return "-" if v is None else f"{v:.{d}f}" if isinstance(v, float) else str(v)


def mean(vals):
    vals = [v for v in vals if v is not None]
    return sum(vals) / len(vals) if vals else None


def g4_rows(r: Path):
    out = []
    for x in lines(r / "g4" / "judge.jsonl"):
        rec = x.get("record") or {}
        o, s = rec.get("orders") or {}, rec.get("safety") or {}
        bad = [k for k, ok in (x.get("items") or {}).items() if not ok]
        out.append((x["run"], x["verdict"],
                    f"출고 {o.get('orders_shipped')}/{o.get('orders_total')}, {f(o.get('duration_s'), 1)} s, "
                    f"RTF {f(rec.get('real_time_factor'), 3)}, min_gap {f(s.get('min_gap_m'))} m, near {s.get('near')}"
                    + (f", 어긴 항목: {'; '.join(bad)}" if bad else "") + (f" ({x['note']})" if x.get("note") else "")))
    runs = [x for x in lines(r / "g4" / "judge.jsonl")]
    total = None
    if runs:
        v = [x["verdict"] for x in runs]
        total = ("FAIL" if "FAIL" in v else "PASS" if all(t == "PASS" for t in v) else "판정 못 함",
                 f"PASS {v.count('PASS')} / {len(v)}판, 시간 평균 "
                 f"{f(mean([(x.get('record') or {}).get('orders', {}).get('duration_s') for x in runs]), 1)} s")
    return out, total


def h4_rows(r: Path):
    out, total = [], None
    for x in lines(r / "h4" / "judge.jsonl"):
        if x.get("summary"):
            bad = ", ".join(f"{k}={v}" for k, v in x["items"].items() if v is not True)
            total = (x["verdict"], f"만남 {x['met_runs']}/{x['runs']}판, 청소 O_IN 합 {f(x['cleaner_o_in_sum_s'], 1)} s"
                     + (f"; 합격 아닌 항목: {bad}" if bad else ""))
            continue
        g4 = x.get("g4") or {}
        out.append((x["run"], f"RTF {f(x['rtf'], 3)}",
                    f"출고 {x['orders_shipped']}, STUCK {x['clean_stuck']}, 만남 {'예' if x['met'] else '아니오'}, "
                    f"Q2 뒤 틈 {f(x['q2_gap_m'])} m(엇갈림 {x['q2_touch_n']}), 청소 O_IN {f(x['cleaner_o_in_s'], 1)} s, "
                    f"벽 · 진열대 {f(x['wall_shelf_gap_m'])} m, 기록 끝 {f(x['record_last_t'], 1)} s; G4 항목: "
                    f"IDLE {g4.get('all_robots_idle')}, pode_fsm 죽음 0 {g4.get('pode_fsm_deaths_0')}, "
                    f"접촉 0 {g4.get('contact_0_safety')}(near {(g4.get('safety') or {}).get('near')}, "
                    f"min_gap {f((g4.get('safety') or {}).get('min_gap_m'))} m)"))
    return out, total


def lap_rows(r: Path):
    out, runs = [], lines(r / "lap" / "analysis_lap_main.jsonl")
    for x in runs:
        fa, ch = x["facts"], x["checks"]
        bad = [k for k, v in ch.items() if v not in (True, "n/a")]
        out.append((fa["run"], x["verdict"],
                    f"참 덮음 {f(fa.get('coverage_truth'), 4)}, 바퀴 {f(fa.get('lap_time'), 1)} s, "
                    f"RTF {f(fa.get('rtf'), 3)}, 거짓 BLOCKED {fa.get('n_false_blocked')}, STUCK {fa.get('clean_stuck')}, "
                    f"ERROR {fa.get('n_error')}" + (f", 합격 아닌 항목: {', '.join(bad)}" if bad else "")))
    total = None
    if runs:
        v = [x["verdict"] for x in runs]
        total = ("fail" if "fail" in v else "pass" if all(t == "pass" for t in v) else "판정 못 함",
                 f"pass {v.count('pass')} / {len(v)}판, 참 덮음 평균 "
                 f"{f(mean([x['facts'].get('coverage_truth') for x in runs]), 4)}")
    return out, total


def cart_rows(r: Path):
    out, total = [], None
    for x in lines(r / "cart" / "judge.jsonl"):
        if x.get("summary"):
            total = (x["verdict"], f"판 {x['runs']}(유효 {x['valid_runs']}) / {x['repeats']}, launch 끝 "
                     f"{'예' if x['launch_done'] else '아니오'}")
            continue
        out.append((f"판 {x['run']}", "유효" if x["valid"] else "무효",
                    f"{x['status']}, 접촉 {x['collisions']}, 10 s 멈춤 {x['blocked']}, 구간 {f(x['time_s'], 1)} s, "
                    f"몸 최소 {f(x['body_min_m'])} m, RTF {f(x['rtf'], 3)}"
                    + (f", 어김: {', '.join(x['fails'])}" if x["fails"] else "")))
    rows = [x for x in lines(r / "cart" / "judge.jsonl") if not x.get("summary")]
    if total and rows:
        total = (total[0], total[1] + f", 성공 {sum(bool(x['ok']) for x in rows)}, 몸 최소 "
                 f"{f(min((x['body_min_m'] for x in rows if x['body_min_m'] is not None), default=None))} m, 구간 평균 "
                 f"{f(mean([x['time_s'] for x in rows]), 1)} s")
    return out, total


def main(r: Path) -> int:
    print(f"# 좁은 틈 costmap 회귀 판 요약 ({r})\n")
    print("| 장면 | 판 | 판정 | 값 | 기존 값(비교용) |")
    print("|---|---|---|---|---|")
    for key, fn in (("g4", g4_rows), ("h4", h4_rows), ("lap", lap_rows), ("cart", cart_rows)):
        rows, total = fn(r)
        if not rows and total is None:
            print(f"| {NAMES[key]} | - | 기록 없음 | - | {BASELINE[key]} |")
            continue
        for run, verdict, text in rows:
            print(f"| {NAMES[key]} | {run} | {verdict} | {text} |  |")
        if total:
            print(f"| {NAMES[key]} | **종합** | **{total[0]}** | {total[1]} | {BASELINE[key]} |")
        else:
            print(f"| {NAMES[key]} | **종합** | 판정 줄 없음 | - | {BASELINE[key]} |")
    return 0


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path.home() / "gz_runs" / "ngc1211"))
