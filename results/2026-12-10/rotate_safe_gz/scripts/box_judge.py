#!/usr/bin/env python3
"""상자 판 판정(2026-12-09). 판 폴더의 bag(mcap)과 board_mover.jsonl을 읽는다.

    python3 box_judge.py <판 폴더>... [--json out.jsonl]   # 판마다 한 줄 JSON과 G-B 종합. 불합격 4, 판정 못 함 3
    python3 box_judge.py --check <판 폴더>                 # 무효 판(B0)이면 까닭을 찍고 끝 코드 3
    python3 box_judge.py --early <판 폴더>...              # 같은 항목(B1 · B2 · B3)이 두 판에서 깨졌으면 끝 코드 5

G-B 종합: 무효 판은 세지 않는다. 불합격 판이 있으면 불합격, 판정 못 함 판이 있거나 유효 판이 NEED(5)보다
적으면 판정 못 함, 아니면 합격. 같은 판 이름이 두 번 들어오면 입력 오류(끝 코드 2).

항목(합격 True · 불합격 False · 판정 못 함 None):
- B0 유효: 실시간 비 ≥ 0.9, 상자 모델 자세 기록이 있고 놓은 자리와 0.01 m 안. 아니면 무효(판정하지 않음).
- B1 접촉 0: 상자가 놓인 동안 청소 로봇 발자국(fleet_core.coverage.FOOTPRINT)과 상자 사이 최소 몸 틈 > 0 mm,
  상자 모서리가 몸 안에 들지 않음.
- B2 갇힘 0: CLEAN_STUCK 0개.
- B3 남은 줄 끝까지: 바퀴 1의 CLEAN_LAP_DONE이 시뮬 900 s 안에 있고, CLEAN_LINE_UNCLEANED로 알린 줄 k를
  그 뒤 같은 바퀴(첫 CLEAN_LAP_DONE 전)에 CLEAN_SENT line k로 다시 보내지 않았다.
사건 기록에 청소 로봇 CLEAN_ 사건이 하나도 없으면 사건으로 세는 항목은 판정 못 함이다.
새 사건(CLEAN_LINE_UNCLEANED · CLEAN_BOX_BACKUP)이 없는 판(main 동작)도 같은 항목으로 판정한다.
몸 틈 셈은 G9 analyze.py(gz_common.box_gap), 참 덮음은 G9b yield_metrics.py(gz_common.line_coverage)와 같다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gz_common as gc  # noqa: E402
import scenes  # noqa: E402

NEED = 5  # G-B 합격에 있어야 할 유효 판 수(기준 문서 2절). 명령 줄로 바꾸지 않는다
EARLY = ("B1_contact_0", "B2_stuck_0", "B3_rest_to_end")

POSE_TOL = 0.01
CLEANER = scenes.CLEANER


PLACED_RULES = ("first_ok", "first_model")


def box_present(mover, box_xy, rule="first_ok"):
    """board_mover 기록에서 (놓인 시각, 치운 시각, 모델 기록이 있나, 자세 오차 최댓값, 첫 모델 자세).
    놓인 시각(rule): first_ok(12-10까지)는 ok: true인 첫 놓기 응답, 없으면 첫 놓기 시도 뒤 첫 모델 기록.
    first_model(12-11 사용자 결정, 다음 판부터)은 첫 놓기 시도 뒤 첫 모델 기록(응답이 늦어도 모델은 이미 있다).
    치운 시각은 ok: true인 첫 치우기 응답(판 끝 뒤 치움 포함). 놓기 시도 전 모델 기록은 이 판의 상자가 아니므로
    넣지 않는다(G9와 같다)."""
    if rule not in PLACED_RULES:
        raise ValueError(f"placed rule {rule!r} is not one of {PLACED_RULES}")
    tries = [r["t"] for r in mover if r.get("ev") == "place"]
    oks = [r["t"] for r in mover if r.get("ev") == "place" and r.get("ok")]
    models = [r for r in mover if r.get("ev") == "model" and r["t"] >= tries[0]] if tries else []
    first_model = next((r["t"] for r in models), None)
    placed = first_model if rule == "first_model" else oks[0] if oks else first_model
    removed = None if placed is None else next(
        (r["t"] for r in mover if r.get("ev") == "remove" and r.get("ok") and r["t"] >= placed), None)
    err = max((math.hypot(r["x"] - box_xy[0], r["y"] - box_xy[1]) for r in models), default=None)
    pose = (models[0]["x"], models[0]["y"]) if models else None
    return placed, removed, bool(models), err, pose


def facts_of(run, truth, events, pairs, mover, lines=None, end_why=None, fp=None):
    """truth: {pode3: [(t, x, y, yaw)]}, events: [(t, code, source, detail)](기록 차례), pairs: 시계 쌍,
    mover: board_mover.jsonl 줄들, lines: 청소 줄 [(a, b, ...)](None이면 참 덮음을 재지 않음)."""
    box = scenes.box_for(run.rpartition("_")[0])
    seq = sorted(truth.get(CLEANER) or [])
    f = {"run": run, "rtf": gc.rtf(pairs), "end_why": end_why, "truth_missing": not seq}
    f["events_missing"] = not any(s == CLEANER and c.startswith("CLEAN_") for _, c, s, _ in events)
    placed, removed, seen, err, pose = box_present(mover, box.xy)
    f["box"] = {"xy": list(box.xy), "placed": placed, "removed": removed, "model_seen": seen,
                "model_err": err, "model_xy": pose}
    # 몸 틈: Gazebo가 알린 모델 자세로, 놓인 동안만
    end = max((s[0] for s in seq), default=0.0)
    f["min_gap"], f["box_inside"] = None, None
    if pose is not None and placed is not None and seq:
        rect = gc.box_rect(pose, box.half, box.hy)
        t1 = removed if removed is not None else end
        least, inside = math.inf, False
        for t, x, y, yaw in seq:
            if placed <= t <= t1:
                g, ins = gc.box_gap(rect, x, y, yaw, fp)
                least, inside = min(least, g), inside or ins
        if least < math.inf:
            f["min_gap"], f["box_inside"] = least, inside
    f["min_gap_mm"] = None if f["min_gap"] is None else round(f["min_gap"] * 1000, 1)
    # 사건(첫 바퀴 = 첫 CLEAN_LAP_DONE보다 기록 차례가 앞)
    k_lap = gc.first_index(events, "CLEAN_LAP_DONE", CLEANER)
    lap = events if k_lap is None else events[:k_lap]
    f["lap_start"] = next((t for t, c, s, _ in events if c == "CLEAN_LAP_START" and s == CLEANER), None)
    f["lap_done"] = None if k_lap is None else events[k_lap][0]
    f["lap_time"] = (None if f["lap_start"] is None or f["lap_done"] is None
                     else f["lap_done"] - f["lap_start"])
    f["clean_stuck"] = gc.count(events, "CLEAN_STUCK", CLEANER)
    unc = gc.uncleaned_lines(lap, CLEANER)
    f["uncleaned"] = [{k: u[k] for k in ("t", "line", "m", "why", "box")} for u in unc]
    f["uncleaned_bad_detail"] = [u["detail"] for u in unc if u["line"] is None]
    resent = []
    for u in unc:
        if u["line"] is None:
            continue
        for t, c, s, d in lap[u["i"] + 1:]:
            m = gc.WHAT.match(d)
            if c == "CLEAN_SENT" and s == CLEANER and m and m.groups() == ("line", str(u["line"])):
                resent.append({"line": u["line"], "t": t})
                break
    f["uncleaned_resent"] = resent
    f["n_uncleaned"] = len(unc)
    f["n_box_backup"] = gc.count(events, "CLEAN_BOX_BACKUP", CLEANER)
    f["n_blocked_wait"] = gc.count(events, "BLOCKED_WAIT", CLEANER)
    f["met_box"] = f["n_blocked_wait"] > 0 or f["n_uncleaned"] > 0
    lap_detail = None if k_lap is None else events[k_lap][3]
    f["coverage_reported"], f["lap_uncleaned"] = gc.lap_done_note(lap_detail)
    f["coverage_truth"] = None
    if lines is not None and seq:  # 바퀴 시작 사건을 놓친 bag은 처음부터
        t0 = -math.inf if f["lap_start"] is None else f["lap_start"]
        t1 = end if f["lap_done"] is None else f["lap_done"]
        cov, length = gc.line_coverage(gc.Track(seq), events, lines, t0, t1, CLEANER)
        f["coverage_truth"] = None if cov is None else gc.weighted(cov, length, cov.keys())
    return f


def invalid(f):
    """B0 무효 까닭들(비면 유효)."""
    why = []
    # RTF를 못 잰 판은 낮은 RTF의 증거가 없으므로 무효(다시 돌기)가 아니라 실패로 센다
    if f["rtf"] is None:
        why.append("RTF not measured (no clock samples)")
    elif f["rtf"] < gc.RTF_MIN:
        why.append(f"real-time factor {f['rtf']} < {gc.RTF_MIN}")
    b = f["box"]
    if not b["model_seen"] or b["model_err"] is None or b["model_err"] > POSE_TOL:
        why.append(f"box pose not recorded or off by {b['model_err']} m")
    return why


def _all(*values):
    if any(v is False for v in values):
        return False
    return None if any(v is None for v in values) else True


def judge(f):
    missing = f["events_missing"]

    def ev(v):
        return None if missing else v

    c = {"B0_valid": not invalid(f)}
    if not c["B0_valid"]:
        return {"checks": c, "pass": False, "verdict": "invalid"}
    c["B1_contact_0"] = None if f["min_gap"] is None else (f["min_gap"] > 0 and not f["box_inside"])
    c["B2_stuck_0"] = ev(f["clean_stuck"] == 0)
    in_time = f["lap_done"] is not None and f["lap_done"] <= scenes.LIMIT_S
    # 문구를 못 읽은 알림이 있으면 그 줄의 다시 보냄을 모른다
    c["B3_rest_to_end"] = ev(False if not in_time or f["uncleaned_resent"] else
                             None if f["uncleaned_bad_detail"] else True)
    v = _all(*c.values())
    return {"checks": c, "pass": v is True, "verdict": {True: "pass", False: "fail", None: "undetermined"}[v]}


def load(run_dir: Path) -> dict:
    truth, events, pairs = gc.load_bag(run_dir, (CLEANER,), CLEANER)
    mover = gc.read_jsonl(run_dir / "board_mover.jsonl")
    return facts_of(run_dir.name, truth, events, pairs, mover, lines=gc.clean_plan().lines,
                    end_why=gc.end_record(run_dir))


def _json_default(v):
    return None if isinstance(v, float) and not math.isfinite(v) else str(v)


def overall_of(rows):
    """G-B 종합(무효 판 빼고): fail · undetermined · pass."""
    valid = [r for r in rows if r["verdict"] != "invalid"]
    if any(r["verdict"] == "fail" for r in valid):
        return "fail", len(valid)
    if any(r["verdict"] != "pass" for r in valid) or len(valid) < NEED:
        return "undetermined", len(valid)
    return "pass", len(valid)


def early_broken(rows):
    """두 판 이상에서 깨진 항목들."""
    return [k for k in EARLY if sum(r["checks"].get(k) is False for r in rows) >= 2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--check", action="store_true", help="무효 판이면 끝 코드 3")
    ap.add_argument("--early", action="store_true", help="같은 항목이 두 판에서 깨졌으면 끝 코드 5")
    a = ap.parse_args()
    names = [r.resolve().name for r in a.runs]
    if len(set(names)) != len(names):
        print(f"같은 판이 두 번 들어옴: {sorted(n for n in set(names) if names.count(n) > 1)}", file=sys.stderr)
        sys.exit(2)
    rows = []
    for run in a.runs:
        f = load(run)
        if a.check:
            why = invalid(f)
            print(json.dumps({"run": run.name, "rtf": f["rtf"], "end_why": f["end_why"], "invalid": why},
                             ensure_ascii=False))
            sys.exit(3 if why else 0)
        row = {"facts": f, **judge(f)}
        rows.append(row)
        print(json.dumps({"run": run.name, "verdict": row["verdict"], "checks": row["checks"],
                          "rtf": None if f["rtf"] is None else round(f["rtf"], 4),
                          "min_gap_mm": f["min_gap_mm"], "clean_stuck": f["clean_stuck"],
                          "lap_done": f["lap_done"], "n_uncleaned": f["n_uncleaned"],
                          "n_box_backup": f["n_box_backup"], "met_box": f["met_box"],
                          "coverage_reported": f["coverage_reported"],
                          "coverage_truth": None if f["coverage_truth"] is None else round(f["coverage_truth"], 4),
                          "lap_time": None if f["lap_time"] is None else round(f["lap_time"], 1)},
                         ensure_ascii=False))
    if a.early:
        broken = early_broken(rows)
        print(json.dumps({"early_stop": broken}, ensure_ascii=False))
        sys.exit(5 if broken else 0)
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False, default=_json_default) + "\n" for r in rows),
                          encoding="utf-8")
    overall, valid = overall_of(rows)
    print(json.dumps({"overall": overall, "valid": valid, "need": NEED,
                      "fail": sum(r["verdict"] == "fail" for r in rows)}, ensure_ascii=False))
    sys.exit({"fail": 4, "undetermined": 3, "pass": 0}[overall])


if __name__ == "__main__":
    main()
