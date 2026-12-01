"""analysis.jsonl을 11.2 기준 판별 표로. python3 table.py analysis.jsonl"""
import json
import sys

rows = [json.loads(x) for x in open(sys.argv[1], encoding="utf-8")]
print("| 판 | CLEAN_STUCK | 출고 | 가장자리 틈 2~4 cm 비율 (p0/p50/p100 mm) | 먼 줄 shift ≠ 0 | "
      "가장자리 다리 제자리 돌기 최대 (다리) | 최소 틈 바깥 벽 / 진열대 | 끝 | 판 길이 | MemAvailable 최저 / gz RSS 최대 |")
print("|---|---|---|---|---|---|---|---|---|---|")
for r in rows:
    frac = r["line_far_shift_nonzero_frac"]
    spin = max(r["edge_legs"], key=lambda e: e["spin_s"]) if r["edge_legs"] else None
    p = r["edge_follow_gap_mm_p0_50_100"]
    m = r.get("monitor", {})
    dur = [ln for ln in r["meta"].splitlines() if "launch exit" in ln]
    print(f"| {r['run']} | {r['clean_stuck']} | {r['shipped']} | {r['edge_follow_in_2_4cm'] * 100:.1f} % "
          f"({p[0]}/{p[1]}/{p[2]}) | {'—' if frac is None else f'{frac * 100:.2f} % ({r['line_far_samples']} 표본)'} | "
          f"{r['edge_spin_max_s']:.2f} s ({spin['leg']}) | {r['min_gap_outer_wall_mm']} / {r['min_gap_shelf_mm']} mm | "
          f"{'모니터 PASS' if m.get('pass') else m} | {dur[0].split('after ')[1].split('s ')[0] if dur else '?'} s | "
          f"{r['mem_available_min_mb']} / {r['gz_rss_max_mb']} MB |")
print("LOCALIZING>30s:", {r["run"]: r["localizing_over_30s"] for r in rows if r["localizing_over_30s"]},
      "MEMSTOP:", [r["run"] for r in rows if r["memstop"]])
print("edge spins:", {r["run"]: [(e["leg"], e["spin_s"]) for e in r["edge_legs"]] for r in rows})
