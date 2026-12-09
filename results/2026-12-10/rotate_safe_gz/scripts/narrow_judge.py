#!/usr/bin/env python3
"""좁은 곳 판 판정(2026-12-09). 판 폴더의 bag(mcap)과 end_watch.jsonl을 읽는다.

    python3 narrow_judge.py <판 폴더>... [--json out.jsonl] [--summary out.md] [--test keep] [--base main]
        # 판마다 한 줄 JSON, 장면별 판정. 장면 판정이 하나라도 합격이 아니면(불합격 · 판정 못 함) 끝 코드 4
    python3 narrow_judge.py --check <판 폴더>   # 버릴 판이면 까닭을 찍고 끝 코드 3
    python3 narrow_judge.py --early <판 폴더>... # 장면마다 같은 항목(N1 · N2)이 시험 칸 두 판에서 깨졌으면 끝 코드 5

판 폴더 이름은 <장면>_<칸>_<번호>(scenes.parse_run). 버릴 판(G9b와 같다): 실시간 비 < 0.9, end_watch 끝 까닭이
laps_end · limit이 아님, MEMSTOP. 버린 판은 세지 않는다.
판마다 내는 값: 접촉 수(로봇 쌍 + 벽 · 진열대), 로봇 사이 최소 몸 틈 mm, CLEAN_DEADLOCK 수, 900 s 안에 바퀴와
주문을 끝냈는가, 출고 수, CLEAN_HOME · CLEAN_KEEP_LINE · CLEAN_HOLD 수, 덮음(관제 · 참).
장면별 판정(시험 칸 --test, 기준 칸 --base):
- N1 접촉 합 0(로봇 쌍 + 벽 · 진열대): 접촉이 확인된 판이 있으면 불합격, 아니면 모르는 판이 있을 때 판정 못 함.
- N2 교착 0: 시험 칸 판 모두 CLEAN_DEADLOCK 0이고 900 s 안에 끝남. 깨진 판이 확인되면 불합격, 아니면 사건이
  빠진 판이 있을 때 판정 못 함.
- N3 출고 ≥ main: fleet8에서 시험 칸 출고 평균 ≥ 기준 칸 출고 평균. 기준 칸 유효 판이 BASE_NEED(2)보다 적으면
  판정 못 함. p3park은 해당 없음(주문 없음).
시험 칸 유효 판이 NEED(5)보다 적으면 불합격이 아닌 한 판정 못 함. --scenes로 준 장면은 유효 판이 없어도
판정 못 함으로 적는다. 같은 판 이름이 두 번 들어오면 입력 오류(끝 코드 2). 새 사건이 하나도 없는 판(main 동작)도 판정한다.
접촉 · 몸 틈 · 참 덮음 셈은 G9b yield_metrics.py(gz_common)와 같다.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gz_common as gc  # noqa: E402
import scenes  # noqa: E402

CLEANER = scenes.CLEANER
NEED, BASE_NEED = 5, 2  # 장면마다 시험 칸 · fleet8 기준 칸 유효 판 수(기준 문서 2절). 명령 줄로 바꾸지 않는다
ROBOTS = (*scenes.TRANSPORTS, CLEANER)


def transport_wait(events):
    """운반 로봇이 구역 · 지점을 기다린 시간 합(s, 적기만): ZONE_WAIT "waits for"부터 그 로봇의 다음 ZONE_GRANTED까지.
    끝까지 못 받으면 마지막 사건 시각까지. 사건 사이 시간이라 ZONE_GRANTED 없이 대기가 풀리는 길(통신 두절,
    경로 바꾸기 실패)에서는 실제 대기보다 길게 나온다."""
    since, total = {}, 0.0
    for t, c, s, d in events:
        if s not in scenes.TRANSPORTS:
            continue
        if c == "ZONE_WAIT" and d.startswith("waits for") and s not in since:
            since[s] = t
        elif c == "ZONE_GRANTED" and s in since:
            total += t - since.pop(s)
    last = events[-1][0] if events else 0.0
    return total + sum(max(0.0, last - t0) for t0 in since.values())


def facts_of(run, truth, events, pairs, lines=None, solid=None, fp=None, end_why=None, memstop=False):
    """truth: {로봇: [(t, x, y, yaw)]}, events: [(t, code, source, detail)](기록 차례), pairs: 시계 쌍,
    lines: 청소 줄(None이면 참 덮음을 재지 않음), solid: (x, y, yaw) -> 벽 · 진열대 몸 틈(None이면 재지 않음)."""
    scene_name, cell, _ = scenes.parse_run(run)
    scene = scenes.SCENES[scene_name]
    tracks = {r: gc.Track(truth.get(r) or []) for r in ROBOTS}
    f = {"run": run, "scene": scene_name, "cell": cell, "rtf": gc.rtf(pairs), "end_why": end_why,
         "memstop": memstop, "truth_missing": [r for r in ROBOTS if not tracks[r]]}
    f["events_missing"] = not any(s == CLEANER and c.startswith("CLEAN_") for _, c, s, _ in events)
    c_ev = [e for e in events if e[2] == CLEANER]
    f["lap_start"] = next((t for t, c, _, _ in c_ev if c == "CLEAN_LAP_START"), None)
    done = next(((t, d) for t, c, _, d in c_ev if c == "CLEAN_LAP_DONE"), None)
    f["lap_done"] = done[0] if done else None
    f["lap_time"] = None if f["lap_start"] is None or done is None else done[0] - f["lap_start"]
    f["coverage_reported"], f["lap_uncleaned"] = gc.lap_done_note(done[1] if done else None)
    shipped = sorted(t for t, c, _, _ in events if c == "ORDER_SHIPPED")
    f["shipped"] = len(shipped)
    f["orders_done"] = shipped[scene.shipped - 1] if scene.shipped and len(shipped) >= scene.shipped else None
    f["finished_in_limit"] = (f["lap_done"] is not None and f["lap_done"] <= scenes.LIMIT_S
                              and (not scene.shipped or (f["orders_done"] is not None
                                                         and f["orders_done"] <= scenes.LIMIT_S)))
    for key, code in (("n_deadlock", "CLEAN_DEADLOCK"), ("n_home", "CLEAN_HOME"),
                      ("n_keep_line", "CLEAN_KEEP_LINE"), ("n_hold", "CLEAN_HOLD")):
        f[key] = gc.count(events, code, CLEANER)
    f["n_stuck"] = gc.count(events, "CLEAN_STUCK", CLEANER)
    f["transport_wait_s"] = round(transport_wait(events), 1)
    # 로봇 사이 몸 틈 · 접촉
    pair_min, pair_contacts = {}, {}
    for i, ra in enumerate(ROBOTS):
        for rb in ROBOTS[i + 1:]:
            key = f"{ra}-{rb}"
            if not tracks[ra] or not tracks[rb]:
                pair_min[key] = pair_contacts[key] = None
                continue
            gaps = gc.pair_gaps(tracks[ra], tracks[rb], fp=fp)
            pair_min[key] = min((g for _, g in gaps), default=None)
            pair_contacts[key] = gc.falls_below(gaps, gc.CONTACT_M) if gaps else None
    f["pair_min_gap"], f["pair_contacts"] = pair_min, pair_contacts
    f["min_body_gap"] = None if not pair_min or None in pair_min.values() else min(pair_min.values())
    f["min_body_gap_mm"] = None if f["min_body_gap"] is None else round(f["min_body_gap"] * 1000, 1)
    f["solid_contacts"] = {}
    if solid is not None:
        for r in ROBOTS:
            if tracks[r]:
                f["solid_contacts"][r] = gc.falls_below(
                    [(t, solid(x, y, yaw)) for t, x, y, yaw in tracks[r].seq], gc.CONTACT_M)
    counts = [*pair_contacts.values(), *f["solid_contacts"].values()]
    f["contacts"] = None if (f["truth_missing"] or not counts or None in counts) else sum(counts)
    # 참 덮음
    f["coverage_truth"] = None
    cleaner = tracks[CLEANER]
    if lines is not None and cleaner:  # 바퀴 시작 사건을 놓친 bag은 처음부터
        end = f["lap_done"] if f["lap_done"] is not None else cleaner.seq[-1][0]
        t0 = -math.inf if f["lap_start"] is None else f["lap_start"]
        cov, length = gc.line_coverage(cleaner, events, lines, t0, end, CLEANER)
        f["coverage_truth"] = None if cov is None else gc.weighted(cov, length, cov.keys())
    return f


def discard(f):
    why = []
    # RTF를 못 잰 판은 낮은 RTF의 증거가 없으므로 무효(다시 돌기)가 아니라 실패로 센다
    if f["rtf"] is None:
        why.append("RTF not measured (no clock samples)")
    elif f["rtf"] < gc.RTF_MIN:
        why.append(f"real-time factor {f['rtf']} < {gc.RTF_MIN}")
    if f.get("end_why") not in ("laps_end", "limit"):
        why.append(f"run did not end normally (end_watch: {f.get('end_why')})")
    if f.get("memstop"):
        why.append("stopped for low memory (MEMSTOP)")
    return why


def _all(*values):
    if any(v is False for v in values):
        return False
    return None if any(v is None for v in values) else True


VERDICT = {True: "pass", False: "fail", None: "undetermined"}


def n1_broken(f):
    return f["contacts"] is not None and f["contacts"] > 0


def n2_broken(f):
    return not f["events_missing"] and (f["n_deadlock"] > 0 or not f["finished_in_limit"])


def judge_scene(scene, test, base, need=0, base_need=0):
    """(항목 {이름: True/False/None/"n/a"}, 판정, 설명 줄들). 시험 칸 유효 판이 need보다 적으면 불합격이 아닌 한 판정 못 함."""
    out, c = [], {}
    if not test:
        c["N1_contact_0"] = c["N2_deadlock_0"] = None
        out.append("시험 칸 판 없음 -> N1 · N2 판정 못 함")
    else:
        ct = [f["contacts"] for f in test]
        # 확인된 실패는 다른 판의 빠진 자료에 가려지지 않는다
        c["N1_contact_0"] = (False if any(n1_broken(f) for f in test) else
                             None if None in ct else True)
        out.append(f"N1 접촉: 판마다 {ct} -> {VERDICT[c['N1_contact_0']]}")
        c["N2_deadlock_0"] = (False if any(n2_broken(f) for f in test) else
                              None if any(f["events_missing"] for f in test) else True)
        out.append(f"N2 교착: CLEAN_DEADLOCK {[f['n_deadlock'] for f in test]}, 900 s 안에 끝남 "
                   f"{[f['finished_in_limit'] for f in test]} -> {VERDICT[c['N2_deadlock_0']]}")
    if scenes.SCENES[scene].shipped:
        if (not test or not base or len(base) < base_need
                or any(f["events_missing"] for f in test + base)):
            c["N3_shipped_ge_main"] = None
            out.append(f"N3 출고: 판 수 시험 {len(test)} · 기준 {len(base)}(필요 {base_need}) -> 판정 못 함")
        else:
            a = statistics.fmean(f["shipped"] for f in test)
            b = statistics.fmean(f["shipped"] for f in base)
            c["N3_shipped_ge_main"] = a >= b
            out.append(f"N3 출고 평균: 시험 {a:.2f} 기준 {b:.2f} -> {VERDICT[c['N3_shipped_ge_main']]}")
    else:
        c["N3_shipped_ge_main"] = "n/a"
        out.append("N3 출고: 해당 없음(주문 없음)")
    # 적기만 하는 값(판정에 넣지 않음): 시험 칸 · 기준 칸 평균
    for name, key in (("CLEAN_HOLD 수", "n_hold"), ("운반 대기 합 s(사건 사이, 부풀 수 있음)", "transport_wait_s")):
        a = statistics.fmean(f[key] for f in test) if test else None
        b = statistics.fmean(f[key] for f in base) if base else None
        out.append(f"적기만, {name} 평균: 시험 {'-' if a is None else f'{a:.1f}'} "
                   f"기준 {'-' if b is None else f'{b:.1f}'}")
    v = VERDICT[_all(*(x for x in c.values() if x != "n/a"))]
    if v != "fail" and len(test) < need:
        v = "undetermined"
        out.append(f"시험 칸 유효 판 {len(test)} < {need} -> 판정 못 함")
    return c, v, out


COLUMNS = ("run", "rtf", "contacts", "min_body_gap_mm", "n_deadlock", "finished_in_limit", "shipped",
           "n_home", "n_keep_line", "n_hold", "n_stuck", "transport_wait_s", "coverage_reported",
           "coverage_truth", "lap_time")


def row_of(f):
    def r(v, n=3):
        return None if v is None else round(v, n)
    return {"run": f["run"], "rtf": r(f["rtf"], 4), "contacts": f["contacts"],
            "min_body_gap_mm": f["min_body_gap_mm"], "n_deadlock": f["n_deadlock"],
            "finished_in_limit": f["finished_in_limit"], "shipped": f["shipped"], "n_home": f["n_home"],
            "n_keep_line": f["n_keep_line"], "n_hold": f["n_hold"], "n_stuck": f["n_stuck"],
            "transport_wait_s": f["transport_wait_s"], "coverage_reported": f["coverage_reported"], "coverage_truth": r(f["coverage_truth"]),
            "lap_time": r(f["lap_time"], 1)}


def summary_md(kept, gone, results, test, base):
    out = [f"# 좁은 곳 판 판정 (시험 칸 {test}, 기준 칸 {base})", "",
           "| " + " | ".join(COLUMNS) + " |", "|" + "---|" * len(COLUMNS)]
    for f in kept:
        r = row_of(f)
        out.append("| " + " | ".join("-" if r[k] is None else str(r[k]) for k in COLUMNS) + " |")
    if gone:
        out += ["", "버린 판: " + ", ".join(f"{n} ({'; '.join(w)})" for n, w in gone)]
    for scene, (c, v, lines) in results.items():
        out += ["", f"## {scene}: {v}", *[f"- {x}" for x in lines],
                f"- 항목: {json.dumps(c, ensure_ascii=False)}"]
    return "\n".join(out) + "\n"


def load(run_dir: Path) -> dict:
    truth, events, pairs = gc.load_bag(run_dir, ROBOTS, CLEANER)
    return facts_of(run_dir.name, truth, events, pairs, lines=gc.clean_plan().lines, solid=gc.solid_gap_fn(),
                    end_why=gc.end_record(run_dir), memstop=(run_dir / "MEMSTOP").exists())


def _json_default(v):
    return None if isinstance(v, float) and not math.isfinite(v) else str(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--summary", type=Path)
    ap.add_argument("--test", default="keep")
    ap.add_argument("--base", default="main")
    ap.add_argument("--check", action="store_true", help="버릴 판이면 끝 코드 3")
    ap.add_argument("--scenes", default="", help="판정할 장면(쉼표). 유효 판이 없는 장면은 판정 못 함")
    ap.add_argument("--early", action="store_true",
                    help="장면마다 같은 항목(N1 · N2)이 시험 칸 두 판에서 깨졌으면 끝 코드 5")
    a = ap.parse_args()
    names = [r.resolve().name for r in a.runs]
    if len(set(names)) != len(names):
        print(f"같은 판이 두 번 들어옴: {sorted(n for n in set(names) if names.count(n) > 1)}", file=sys.stderr)
        sys.exit(2)
    if a.check:
        run = a.runs[0]
        pre = discard({"rtf": gc.RTF_MIN, "end_why": gc.end_record(run), "memstop": (run / "MEMSTOP").exists()})
        # 비정상 끝 · MEMSTOP 판도 bag을 읽어 RTF를 잰다(RTF가 낮으면 실패가 아니라 무효). bag을 못 읽으면 앞 까닭만
        try:
            f = load(run)
        except Exception:
            if not pre:
                raise
            f = None
        why = pre if f is None else discard(f)
        print(json.dumps({"run": run.name, "rtf": None if f is None else f["rtf"], "discard": why},
                         ensure_ascii=False))
        sys.exit(3 if why else 0)
    kept, gone, rows = [], [], []
    for run in a.runs:
        f = load(run)
        why = discard(f)
        rows.append({"facts": f, "discard": why})
        (gone.append((run.name, why)) if why else kept.append(f))
        print(json.dumps({"run": run.name, "discard": why, **row_of(f)}, ensure_ascii=False))
    if a.early:
        stop = {}
        for scene in sorted({f["scene"] for f in kept}):
            test = [f for f in kept if f["scene"] == scene and f["cell"] == a.test]
            broken = [k for k, fn in (("N1_contact_0", n1_broken), ("N2_deadlock_0", n2_broken))
                      if sum(fn(f) for f in test) >= 2]
            if broken:
                stop[scene] = broken
        print(json.dumps({"early_stop": stop}, ensure_ascii=False))
        sys.exit(5 if stop else 0)
    results = {}
    # 버린 판만 있는 장면도 판정한다(판정 못 함)
    seen = {r["facts"]["scene"] for r in rows} | {x for x in a.scenes.split(",") if x}
    for scene in [s for s in scenes.SCENES if s in seen]:
        runs = [f for f in kept if f["scene"] == scene]
        results[scene] = judge_scene(scene, [f for f in runs if f["cell"] == a.test],
                                     [f for f in runs if f["cell"] == a.base], NEED, BASE_NEED)
        c, v, lines = results[scene]
        print(json.dumps({"scene": scene, "test": a.test, "base": a.base, "verdict": v, "checks": c},
                         ensure_ascii=False))
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False, default=_json_default) + "\n" for r in rows),
                          encoding="utf-8")
    if a.summary:
        a.summary.write_text(summary_md(kept, gone, results, a.test, a.base), encoding="utf-8")
    if not results or any(v != "pass" for _, v, _ in results.values()):
        sys.exit(4)


if __name__ == "__main__":
    main()
