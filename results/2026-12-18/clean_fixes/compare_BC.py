#!/usr/bin/env python3
"""비킬 자리 후보를 거르는 띠 줄이기 견주기(real1217 README 10.1 B · C): 관제 기록을 ROS 없이 다시 넣는다.

    python results/2026-12-18/clean_fixes/compare_BC.py --out compare_BC          # 네 판 × 네 칸
    python results/2026-12-18/clean_fixes/compare_BC.py --report compare_BC       # 저장한 결과로 표만 다시

칸(재생할 때의 관제 파라미터 = 기록의 파라미터 + 아래 스위치):
  짝        끔으로 재생하며 비킬 자리 찾기(_clean_yield_leg)를 부를 때마다 같은 상태에서 아래 SHADOWS를 그림자로
            불러 결과(비킬 자리 · 없음)를 적는다. 그림자의 결과는 버린다(사건도 내지 않는다). 재생이 기록과 같아야 한다
  (가) 켬   clean_yield_band_ahead
  (나) 켬   clean_yield_margin_zero
  둘 다 켬  둘 다
켬 칸은 기록의 로봇 보고를 그대로 넣으므로(열린 고리) 결정이 달라진 뒤의 상태는 실제 판과 다르다.
기록의 clean_yield_fast는 없음(끔)이다. 그림자는 clean_yield_fast 끔 · 켬 둘로 부른다.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parent / "yield_stall"), str(ROOT / "tools"), str(ROOT / "pc/fleet_core")]

import replay_check as rc  # noqa: E402

RUNS = rc.RUNS
A, B = "clean_yield_band_ahead", "clean_yield_margin_zero"
CELLS = {"짝": {}, "(가) 켬": {A: True}, "(나) 켬": {B: True}, "둘 다 켬": {A: True, B: True}}
# 그림자 호출: 이름 → 바꿀 파라미터
SHADOWS = {"끔+fast": {"clean_yield_fast": True},
           "(가)": {A: True}, "(가)+fast": {A: True, "clean_yield_fast": True},
           "(나)": {B: True}, "(나)+fast": {B: True, "clean_yield_fast": True},
           "둘 다": {A: True, B: True}, "둘 다+fast": {A: True, B: True, "clean_yield_fast": True}}
NO_PLACE = "no place out of its way"
NOTES = """## 읽는 법(표를 보고 적음)
- (가)는 18번 모두 끔과 같은 자리 · 같은 없음이다. 후보를 거르는 앞 띠는 첫 구간 전체 + 그 뒤 1.0 m인데, 가까운
  후보 둘레의 띠는 늘 그 안이었다. box3_3 109.8 s는 첫 구간이 보고받은 실제 경로((1.66, 0.15)까지)라 앞 띠가 남은 길
  거의 전부다(뺀 것은 그 뒤 W 쪽 세 점뿐).
- (나)는 box3_2 90.0 s에 (0.138, 0.363)을 찾았다(분석 10.1과 같은 자리). 끝까지 다시 넣으면 비키러 간 뒤 95.6 s에
  같은 상대 때문에 결국 집으로 갔다(열린 고리라 실제 판에서 어떨지는 모름). 나머지 11번은 자리를 바꿔, 고른 자리가
  띠 반폭 0.235 m 바로 밖(0.235 ~ 0.250 m)이 됐다. 끔보다 앞 띠에 0.04 ~ 0.08 m 가깝다.
- box3_3 109.8 s · 154.9 s는 어느 칸에서도 자리가 없다. run1 29.1 s · box3_1 28.6 s · 192.8 s · box3_3 26.5 s(상자 곁, A)도 그렇다.
- '상대 뒤쪽 가로지름 허용'은 코드로 넣을 것이 없었다. 띠는 상대의 지금 자리에서 시작하고(_clean_way), 비킬 길의
  가로지름 검사는 그 앞 띠(_band_ahead)만 보므로 지난 쪽을 가로지르는 길은 끔에서도 막지 않는다. 지금 자리 바로 뒤를
  지나는 길은 '상대 곁 지남'(몸 폭 0.17 m) 검사가 막고, 이것은 그대로다. 그래서 (나)는 여유 0만 바꾼다.
- 시간: 짝 칸은 부를 때마다 그림자 일곱을 더 부르고 네 판을 함께 돌려, 벽시계 값이 혼자 돌릴 때보다 크다
  (box3_3 26.5 s 끔: 혼자 6.47 s, 여기 12.15 s). 켬 칸의 가장 긴 시간 차이는 이 흔들림 안으로 본다.
"""
METHOD = """# 비킬 자리 후보를 거르는 띠 줄이기: (가) 앞 띠만 · (나) 여유 0 견주기

## 정한 방법(결과를 보기 전에 적음)
- 사용자 지시: "비킬 자리 후보를 거르는 띠를 상대 앞 1.0 m로 줄이거나, 상대 뒤쪽 가로지름 허용 · 여유 0 —
  기록 다시 넣기로 더 나은 쪽."
- 더 나은 쪽: ① 네 판을 끝까지 다시 넣었을 때 '비킬 곳이 없어 집으로 감'(CLEAN_HOME … no place out of its way)
  수의 합이 더 적은 쪽. ② ①이 같으면, 짝 칸의 그림자 호출(같은 상태, clean_yield_fast 끔)에서 고른 자리가
  상대 앞 띠(_band_ahead) 가운데 선에서 더 먼 쪽(고른 자리들의 가장 작은 거리, 그다음 평균).
- 결과를 본 뒤 더한 것: ①은 끔보다 줄어야 채운 것으로 본다. 처음 방법대로면 둘 다 7번이라 ②로 가서, 끔과
  결과가 똑같은 (가)가 '앞 띠에서 더 멀다'로 이긴다. 그것은 고침의 효과가 아니므로 이 조건을 더했다.
- 끔 재생(짝 칸)이 기록과 같아야 이 견주기를 믿는다. 켬 칸은 열린 고리라 결정이 달라진 뒤의 상태는 실제 판과 다르다.
"""


def play(name: str, cell: str) -> dict:
    import replay as rp
    from fleet_core.traffic.zone.cleaning import _path_gap

    path = rc.record(name)
    lines, (head, *rest), _ = rp._read(path)
    head = dict(head, params={**head["params"], **CELLS[cell]})
    now = [0.0]
    core = rp.start_core(head, lambda: now[0])
    produced = []
    core.record_to(produced.append)
    t = core.traffic
    calls = []
    real = t._clean_yield_leg

    def where(leg, band, ahead):
        if leg is None:
            return None
        end = leg.points[-1]
        return {"at": [round(v, 3) for v in end], "ahead_gap": round(_path_gap(end, ahead), 3),
                "band_gap": round(_path_gap(end, band), 3), "points": len(leg.points)}

    def timed(m, other):
        band = t._clean_band(other, full=True) or [(other.x, other.y)]
        way = t._clean_way(other, full=True)
        first = way[1] if way is not None and way[0] == band else 1
        ahead = t._band_ahead(band) if first == 1 else t._band_ahead(band, first)
        t0 = time.perf_counter()
        leg = real(m, other)
        took = time.perf_counter() - t0
        row = {"t": now[0], "for": other.name, "me": [round(m.x, 3), round(m.y, 3)],
               "this": where(leg, band, ahead), "this_s": round(took, 3)}
        if cell == "짝":
            for label, change in SHADOWS.items():
                params, event, out = t.params, t._event, len(t._out)
                t.params, t._event = replace(params, **change), lambda *a, **k: None
                try:
                    t1 = time.perf_counter()
                    got = real(m, other)
                    row[label + "_s"] = round(time.perf_counter() - t1, 3)
                finally:
                    t.params, t._event = params, event
                    del t._out[out:]
                row[label] = where(got, band, ahead)
        calls.append(row)
        return leg

    t._clean_yield_leg = timed
    began = time.perf_counter()
    for entry in rest:
        if "in" not in entry:
            continue
        now[0] = entry["t"]
        getattr(core, entry["in"])(*rp._arguments(entry))
    events = [(e["t"], e["robot"], e["code"], e["detail"]) for e in map(json.loads, produced)
              if e.get("out") == "EventOut"]
    cleaners = set(head.get("cleaners", ()))
    mine = [e for e in events if e[1] in cleaners]
    return {"run": name, "cell": cell, "wall_s": round(time.perf_counter() - began, 1),
            "yield_calls": len(calls), "yield_found": sum(c["this"] is not None for c in calls),
            "yield_max_s": round(max((c["this_s"] for c in calls), default=0.0), 3),
            "yields_sent": sum(c == "CLEAN_YIELD" and " for " in d and " to (" in d for _, _, c, d in mine),
            "homes": sum(c == "CLEAN_HOME" for _, _, c, d in mine),
            "homes_no_place": sum(c == "CLEAN_HOME" and NO_PLACE in d for _, _, c, d in mine),
            "stops": sum(c == "CLEAN_YIELD" and d.startswith("stops for") for _, _, c, d in mine),
            "flaps": len(rc.flaps(mine)),
            "same_as_record": lines[1:] == produced[1:] if cell == "짝" else None,
            "home_lines": [[round(t_, 1), d] for t_, _, c, d in mine if c == "CLEAN_HOME"],
            "calls": calls}


def _fmt(w) -> str:
    return "없음" if w is None else f"({w['at'][0]:.3f}, {w['at'][1]:.3f}) 앞 띠 {w['ahead_gap']:.3f} · 띠 {w['band_gap']:.3f}"


def report(rows: list) -> str:
    by = {(r["run"], r["cell"]): r for r in rows}
    out = [f"관제 기록 다시 넣기: {rc.SOURCE}의 네 판, 시간은 이 PC(Windows Python) 벽시계", "",
           "## 판마다 끝까지 다시 넣은 결과(짝 = 끔)", "",
           "| 판 | 칸 | 비킬 자리 찾기 | 찾음 | 비키러 감 | 집으로 감(전체) | 그 가운데 비킬 곳 없음 | 세움 | 되풀이 | 찾기 가장 긴(s) | 기록과 같음 |",
           "|---|---|---|---|---|---|---|---|---|---|---|"]
    for n in RUNS:
        for c in CELLS:
            r = by.get((n, c))
            if r is None:
                continue
            same = "-" if r["same_as_record"] is None else ("같음" if r["same_as_record"] else "다름")
            out.append(f"| {n} | {c} | {r['yield_calls']} | {r['yield_found']} | {r['yields_sent']} | {r['homes']} | "
                       f"{r['homes_no_place']} | {r['stops']} | {r['flaps']} | {r['yield_max_s']:.2f} | {same} |")
    out += ["", "## 짝: 끔으로 다시 넣으며 같은 상태에서 그림자로 부른 결과", "",
            "자리는 (x, y)와 그 자리에서 상대의 앞 띠(_band_ahead) · 남은 길 전체 띠 가운데 선까지의 거리(m). "
            "띠 반폭(clean_yield_band_m/2 + footprint)은 0.235 m다.", ""]
    labels = ["this", *SHADOWS]
    out += ["| 판 · 시각 | 청소 로봇 → 상대 | " + " | ".join("끔" if x == "this" else x for x in labels) + " |",
            "|---|---|" + "---|" * len(labels)]
    for n in RUNS:
        r = by.get((n, "짝"))
        for call in (r or {}).get("calls", []):
            out.append(f"| {n} {call['t']:.1f} s | ({call['me'][0]:.2f}, {call['me'][1]:.2f}) → {call['for']} | "
                       + " | ".join(_fmt(call.get(x)) for x in labels) + " |")
    out += ["", "그림자 호출 합계(판마다 찾은 수 / 부른 수):", "",
            "| 판 | " + " | ".join("끔" if x == "this" else x for x in labels) + " |", "|---|" + "---|" * len(labels)]
    for n in RUNS:
        r = by.get((n, "짝"))
        if r is None:
            continue
        cs = r["calls"]
        out.append(f"| {n} | " + " | ".join(f"{sum(c.get(x) is not None for c in cs)}/{len(cs)}" for x in labels) + " |")
    slow = {x: max((c.get(x + "_s", c.get("this_s") if x == "this" else 0) for r in rows if r["cell"] == "짝"
                    for c in r["calls"]), default=0) for x in labels}
    out += ["", "그림자 호출 가운데 가장 긴 시간(s): " + ", ".join(f"{'끔' if x == 'this' else x} {s:.2f}" for x, s in slow.items())]
    out += ["", "## 집으로 감의 때와 까닭(칸마다)", ""]
    for n in RUNS:
        for c in CELLS:
            r = by.get((n, c))
            if r:
                out.append(f"- {n} {c}: " + ("; ".join(f"{t_:.1f} s {d[:70]}" for t_, d in r["home_lines"]) or "없음"))
    return "\n".join(out)


def judge(rows: list) -> str:
    """정한 방법대로 (가) · (나)를 견준다."""
    by = {(r["run"], r["cell"]): r for r in rows}
    homes = {c: sum(by[n, c]["homes_no_place"] for n in RUNS if (n, c) in by) for c in CELLS}
    pairs = [c for r in rows if r["cell"] == "짝" for c in r["calls"]]
    gaps = {x: [c[x]["ahead_gap"] for c in pairs if c.get(x)] for x in ("(가)", "(나)")}
    out = ["## 판정(정한 방법대로)", "",
           "| 칸 | 비킬 곳 없어 집으로 감(네 판 합) | 그림자에서 찾은 수 | 고른 자리의 앞 띠 거리 최소 · 평균(m) |",
           "|---|---|---|---|"]
    for cell, x in (("짝", None), ("(가) 켬", "(가)"), ("(나) 켬", "(나)"), ("둘 다 켬", "둘 다")):
        g = [c["this"]["ahead_gap"] for c in pairs if c.get("this")] if x is None else (
            gaps.get(x) or [c[x]["ahead_gap"] for c in pairs if c.get(x)])
        found = f"{len(g)}/{len(pairs)}"
        out.append(f"| {'끔' if x is None else cell} | {homes.get(cell, '-')} | {found} | "
                   + (f"{min(g):.3f} · {sum(g) / len(g):.3f}" if g else "-") + " |")
    a, b, off = homes.get("(가) 켬"), homes.get("(나) 켬"), homes.get("짝")
    if a is None or b is None or off is None:
        return "\n".join(out)
    # 그림자에서 끔과 다른 결과를 낸 부름
    for x in ("(가)", "(나)"):
        more = sum(c.get(x) is not None and c.get("this") is None for c in pairs)
        diff = sum((c.get(x) or {}).get("at") != (c.get("this") or {}).get("at") for c in pairs)
        out.append(f"- 그림자 {x}: 끔과 다른 결과 {diff}/{len(pairs)}번, 그 가운데 끔은 없음 · {x}은 자리 {more}번")
    better = [(n, x) for n, x in ((a, "(가)"), (b, "(나)")) if n < off]
    if not better:
        out += ["", f"더 나은 쪽: **없음** — 끔 {off}번에 견줘 (가) {a}번 · (나) {b}번으로 둘 다 집으로 감을 줄이지 못했다(①). "
                "②는 ①을 채운 쪽끼리만 견주므로 따지지 않는다."]
    elif len(better) == 1 or a != b:
        n, x = min(better)
        out += ["", f"더 나은 쪽: **{x}** — 집으로 감이 끔 {off}번에서 {n}번으로 줄었다(①)."]
    else:
        ka = (min(gaps["(가)"], default=-1.0), sum(gaps["(가)"]) / max(len(gaps["(가)"]), 1))
        kb = (min(gaps["(나)"], default=-1.0), sum(gaps["(나)"]) / max(len(gaps["(나)"]), 1))
        win = "(가)" if ka > kb else "(나)" if kb > ka else "같음"
        out += ["", f"더 나은 쪽: **{win}** — 집으로 감은 둘 다 {a}번(끔 {off}번)이고, 앞 띠 거리 최소 · 평균이 "
                f"(가) {ka[0]:.3f} · {ka[1]:.3f}, (나) {kb[0]:.3f} · {kb[1]:.3f}(②)."]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="compare_BC")
    ap.add_argument("--report")
    ap.add_argument("--runs", nargs="+", default=list(RUNS))
    ap.add_argument("--cells", nargs="+", default=list(CELLS))
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    log = HERE / f"{args.report or args.out}.jsonl"
    rows = [json.loads(x) for x in log.read_text(encoding="utf-8").splitlines()] if log.exists() else []
    if not args.report:
        for name in args.runs:
            rc.record(name)
        have = {(r["run"], r["cell"]) for r in rows}
        todo = [(n, c) for n in args.runs for c in args.cells if (n, c) not in have]
        with ProcessPoolExecutor(args.jobs) as pool:
            for row in pool.map(play, *zip(*todo, strict=True)) if todo else ():
                rows.append(row)
                with log.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(row, ensure_ascii=False) + "\n")
                print(f"{row['run']} {row['cell']}: 찾기 {row['yield_calls']}번 · 찾음 {row['yield_found']}, "
                      f"집으로 {row['homes']}(비킬 곳 없음 {row['homes_no_place']}), 비키러 {row['yields_sent']}, "
                      f"기록과 같음 {row['same_as_record']}, 벽시계 {row['wall_s']} s", flush=True)
    rows.sort(key=lambda r: (RUNS.index(r["run"]), list(CELLS).index(r["cell"])))
    text = report(rows)
    log.with_suffix(".md").write_text(METHOD + "\n" + judge(rows) + "\n\n" + NOTES + "\n" + text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
