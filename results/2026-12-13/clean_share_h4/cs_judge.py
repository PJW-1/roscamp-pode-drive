#!/usr/bin/env python3
"""clean_share H4 세 판 판정(run_cs.sh가 만든 <R>/run1 ~ run3). 설치본과 ROS를 source한 셸에서 돈다(bag 읽기).

    cs_judge.py <R> [--json <파일>]     끝 코드 0 합격, 1 불합격, 2 판정 못 함

판마다(무효가 아닌 판):
- H4 기능 여덟 항목: h4_judge.py(narrow_gap_costmap/scripts/h4)의 함수로 analyze_h4.analyze를 돌려 한 판 overall()을 낸다.
  여덟 항목 = h4_merge_gate.REQUIRED_ITEMS에서 시간 항목(TIME_KEYS)을 뺀 것.
- 도크 D1 ~ D3: dock_check.main(판 폴더).
- O_IN 막힘: g4_judge.run_h4가 내는 h4:cleaner_o_in_blocked_gt_191.6(청소 로봇이 O_IN 0.40 m 안에 선 초, 시뮬 245 s까지 > 191.6 s).
- 시간 항목(time:*, cleaner_o_in_sum_le_274.5, cleaner_o_in_s)은 기록만 한다.
- 옆으로 지나가기(side_pass.py): 판 bag의 참 자세(/podeN/sim/truth, analyze_gz.truth)와 fleet_record.jsonl의 CLEAN_YIELD.
  사건이 1건 이상이면 "기능을 본 판". 참 자세가 빠진 로봇이 있으면(h4_judge.thin_truth) 판정 못 함.
판 폴더에 g4_queue.sh와 같은 이름으로 judge_one.jsonl · dock.json · g4_run.json을, 더해 side_pass.json을 쓴다.
세 판 합(무효가 아닌 판 모두)의 h4_judge overall()은 <R>/h4_judge_all.jsonl에 쓰고 여덟 항목을 같이 본다.

무효 판: DONE이 없음(run_cs.sh가 무효로 친 판 · 끝나지 않은 판) 또는 h4_judge.invalid()가 까닭을 냄
(fleet_record 없음, MEMSTOP, 실시간 비 < 0.9 또는 없음, 칸 가드 감시자가 멈춤). 같은 번호로 다시 돌린다.

종합: 확인된 실패(유효 판의 여덟 항목 · D1 ~ D3 거짓, O_IN 막힘, 세 판 합 항목 거짓)가 있으면 불합격.
없을 때 유효 판이 셋이 아니거나 판정 못 한 값이 있으면 판정 못 함. 모두 알면 기능을 본 판이 2판 이상일 때 합격, 아니면 불합격.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESULTS = HERE.parents[1]
H4_DIR = RESULTS / "2026-12-11" / "narrow_gap_costmap" / "scripts" / "h4"
G4_DIR = RESULTS / "2026-12-11" / "team_dev_sync" / "g4"
ANALYZE_H4_DIR = RESULTS / "2026-12-02" / "cleaner_h4" / "gz"
for p in (HERE, H4_DIR, G4_DIR):
    sys.path.insert(0, str(p))
import dock_check  # noqa: E402
import g4_judge  # noqa: E402
import h4_judge  # noqa: E402
import h4_merge_gate  # noqa: E402
import side_pass  # noqa: E402

EIGHT = tuple(k for k in h4_merge_gate.REQUIRED_ITEMS if k not in h4_merge_gate.TIME_KEYS)
BLOCKED = f"h4:cleaner_o_in_blocked_gt_{g4_judge.H4_O_IN_BLOCKED}"
RUNS = (1, 2, 3)
FEATURE_MIN_RUNS = 2
EXIT = {"pass": 0, "fail": 1, "undecidable": 2}


def domain_of(d: Path):
    try:
        return json.loads((d / "cs_meta.json").read_text(encoding="utf-8"))["domain"]
    except (OSError, ValueError, KeyError, TypeError):
        return None


class RealAnalysis:
    """analyze_h4 · h4_judge로 한 판을 분석하고 그 bag의 참 자세를 남긴다(bag은 한 번만 읽는다)."""

    def __init__(self):
        sys.path.insert(0, str(ANALYZE_H4_DIR))
        import analyze_h4  # noqa: E402 - 원본 자리에서(h4_judge.main과 같이)
        self.a = analyze_h4
        self.gz = analyze_h4.gz
        h4_judge.count_truth(self.gz)
        self.truths: dict[str, dict] = {}
        orig = self.gz.truth

        def keep(path, *args, **kwargs):
            tr = orig(path, *args, **kwargs)
            self.truths[str(path)] = tr
            return tr
        keep._counted = True
        self.gz.truth = keep

    def __call__(self, d: Path):
        found = self.a.analyze(d)
        bag = str(d / "bag")
        found["truth_samples"] = h4_judge.TRUTH_SAMPLES.get(bag, {})
        row = {**h4_judge.run_row(found), "g4": h4_judge.g4_items(d)}
        rec = self.gz.record(d / "fleet_record.jsonl")
        return row, self.truths.get(bag), rec


def blocked_of(t, g4: dict):
    """O_IN 막힘: g4_judge가 막힘 까닭을 냈거나, 분석한 O_IN 앞 초가 문턱을 넘으면 True.
    g4_judge가 판정을 못 했고(도메인 정보 등) 초가 문턱 안이면 None. 초를 모르면 None."""
    if BLOCKED in g4.get("reasons", []):
        return True
    if not isinstance(t, (int, float)):
        return None
    if t > g4_judge.H4_O_IN_BLOCKED:
        return True
    return None if g4.get("undetermined") else False


def judge_run(d: Path, analysis) -> dict:
    """한 판. analysis(d) -> (h4_judge 판 줄, 참 자세 또는 None, fleet_record 줄)."""
    out = {"run": d.name, "status": None, "invalid_why": [], "items": {}, "dock": {}, "blocked": None,
           "time_record": {}, "side_pass_n": None, "feature": None, "undetermined": []}
    if not d.is_dir():
        return {**out, "status": "missing"}
    why = h4_judge.invalid(d)
    if not (d / "DONE").is_file():
        extra = (d / "INVALID").read_text(encoding="utf-8", errors="replace").strip() if (d / "INVALID").is_file() else ""
        why = [*why, extra or "no DONE (unfinished or marked invalid by run_cs.sh)"]
    if why:
        return {**out, "status": "invalid", "invalid_why": why}
    out["status"] = "valid"
    try:
        row, truth, rec = analysis(d)
    except Exception as exc:  # 분석 도구 오류는 그 판 판정 못 함
        out["undetermined"].append(f"analysis error: {exc!r}")
        return out
    one = h4_judge.overall([row])
    (d / "judge_one.jsonl").write_text(json.dumps(row, ensure_ascii=False) + "\n"
                                       + json.dumps(one, ensure_ascii=False) + "\n", encoding="utf-8")
    out["row"] = row
    out["items"] = {k: one["items"].get(k) for k in EIGHT}
    dock = dock_check.main(d)
    (d / "dock.json").write_text(json.dumps(dock, indent=1), encoding="utf-8")
    out["dock"] = {k.split(" ")[0]: v for k, v in (dock.get("items") or {}).items()}
    if dock.get("verdict") not in ("PASS", "FAIL"):
        out["undetermined"].append(f"dock: {dock.get('why')}")
    dom = domain_of(d)
    g4 = g4_judge.run_h4(d, str(dom)) if dom is not None else {"reasons": [], "undetermined": "no domain in cs_meta.json"}
    (d / "g4_run.json").write_text(json.dumps(g4), encoding="utf-8")
    if g4.get("undetermined"):
        out["undetermined"].append(f"g4_judge: {g4['undetermined']}")
    t = row.get("cleaner_o_in_s")
    out["blocked"] = blocked_of(t, g4)
    out["time_record"] = {"cleaner_o_in_s": t, "time_reasons": [k for k in g4.get("reasons", [])
                                                                 if h4_merge_gate.is_time(k)],
                          "cleaner_o_in_sum_le_274.5": one["items"].get("cleaner_o_in_sum_le_274.5")}
    missing = h4_judge.thin_truth(row.get("whole_run_touch", {}).get("truth_samples") or {})
    if truth is None or missing:
        out["undetermined"].append(f"side pass: truth poses missing for {missing or 'all robots'}")
    else:
        sp = side_pass.detect(truth, rec)
        (d / "side_pass.json").write_text(json.dumps(sp, indent=1), encoding="utf-8")
        out["side_pass_n"] = len(sp["events"])
        blind = sum((sp.get("unseen_s") or {}).values())
        out["feature"] = True if out["side_pass_n"] >= 1 else (None if blind > 0 else False)
        if out["feature"] is None:
            out["undetermined"].append(f"side pass: none seen but carrier truth missing {blind:.2f} s "
                                       "while the cleaner was on a wide line")
        out["side_pass_events"] = sp["events"]
    return out


def verdict(runs: list[dict], three: dict | None) -> dict:
    """판 결과 셋과 세 판 합 overall() -> {"verdict", "fail", "undecidable", "rerun", "no_feature"}."""
    fail, und = [], []
    valid = [r for r in runs if r["status"] == "valid"]
    seen = sum(r["feature"] is True for r in valid)
    enough = seen >= FEATURE_MIN_RUNS  # 기능은 이미 2판에서 보였다: 나머지 판의 기능 여부는 합격에 쓰지 않는다
    rerun = [r["run"] for r in runs if r["status"] != "valid"]
    for r in valid:
        fail += [f"{r['run']}: {k}" for k in EIGHT if r["items"].get(k) is False]
        fail += [f"{r['run']}: dock {k}" for k, v in r["dock"].items() if v is False]
        if r["blocked"] is True:
            fail.append(f"{r['run']}: {BLOCKED}")
        unknown = [k for k in EIGHT if r["items"].get(k) not in (True, False)]
        unknown += [f"dock {k}" for k in ("D1", "D2", "D3") if r["dock"].get(k) not in (True, False)]
        if r["blocked"] is None:
            unknown.append("O_IN blocked")
        if r["feature"] is None and not enough:
            unknown.append("side pass")
        und += [f"{r['run']}: not judged: {', '.join(unknown)}"] if unknown else []
        und += [f"{r['run']}: {u}" for u in r["undetermined"]
                if not (enough and u.startswith("side pass:"))]
    if rerun:
        und.append("invalid or missing runs (rerun with the same number): " + ", ".join(rerun))
    if valid:
        items = (three or {}).get("items") if isinstance(three, dict) else None
        if not isinstance(items, dict) or three.get("runs") != len(valid):
            und.append("three-run judge missing or not over every valid run")
        else:
            fail += [f"all runs: {k}" for k in EIGHT if items.get(k) is False]
            und += [f"all runs: {k} not judged" for k in EIGHT if items.get(k) not in (True, False)]
    no_feature = [r["run"] for r in valid if r["feature"] is False]
    # 아직 모르는 판(유효 판의 판정 못 함 · 다시 돌릴 판 · 없는 판)이 모두 기능을 보여도 모자라면 이미 불합격이다
    could = seen + sum(r["feature"] is None for r in valid) + (len(RUNS) - len(valid))
    if could < FEATURE_MIN_RUNS:
        fail.append(f"feature seen in {seen} of {len(valid)} runs and at most {could} of {len(RUNS)} "
                    f"(needs {FEATURE_MIN_RUNS})")
    if fail:
        v = "fail"
    elif und:
        v = "undecidable"
    elif seen < FEATURE_MIN_RUNS:
        v = "fail"
        fail.append(f"feature seen in {seen} of {len(valid)} runs (needs {FEATURE_MIN_RUNS})")
    else:
        v = "pass"
    return {"verdict": v, "fail": fail, "undecidable": und, "rerun": rerun, "no_feature": no_feature,
            "feature_runs": seen}


def table(runs: list[dict], res: dict) -> str:
    head = ["run", "status", *EIGHT, "D1", "D2", "D3", "O_IN blocked", "side pass n", "cleaner_o_in_s (기록)"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in runs:
        cells = [r["run"], r["status"] + (f" ({'; '.join(r['invalid_why'])})" if r["invalid_why"] else "")]
        cells += [str(r["items"].get(k)) for k in EIGHT] + [str(r["dock"].get(k)) for k in ("D1", "D2", "D3")]
        cells += [str(r["blocked"]), str(r["side_pass_n"]), str(r["time_record"].get("cleaner_o_in_s"))]
        lines.append("| " + " | ".join(cells) + " |")
    lines.append("")
    lines.append(f"verdict: {res['verdict']} (feature runs {res['feature_runs']})")
    lines += [f"- fail: {x}" for x in res["fail"]] + [f"- undecidable: {x}" for x in res["undecidable"]]
    if res["no_feature"]:
        lines.append("- 기능을 못 본 판: " + ", ".join(res["no_feature"]))
    if res["rerun"]:
        lines.append("- 무효 · 없는 판(같은 번호로 다시): " + ", ".join(res["rerun"]))
    return "\n".join(lines) + "\n"


def judge_run_safe(d: Path, analysis) -> dict:
    """judge_run. 도구 오류(dock_check · g4_judge · side_pass 등)는 그 판만 판정 못 함으로 두고 다른 판은 판정한다."""
    try:
        return judge_run(d, analysis)
    except Exception as exc:
        return {"run": d.name, "status": "valid", "invalid_why": [], "items": {}, "dock": {}, "blocked": None,
                "time_record": {}, "side_pass_n": None, "feature": None,
                "undetermined": [f"tool error: {exc!r}"]}


def judge(root: Path, analysis=None) -> tuple[dict, list[dict], dict | None]:
    analysis = analysis or RealAnalysis()
    runs = [judge_run_safe(root / f"run{i}", analysis) for i in RUNS]
    rows = [r["row"] for r in runs if "row" in r]
    three = None
    if rows and len(rows) == sum(r["status"] == "valid" for r in runs):
        three = h4_judge.overall(rows)
        (root / "h4_judge_all.jsonl").write_text(
            "".join(json.dumps(x, ensure_ascii=False) + "\n" for x in [*rows, three]), encoding="utf-8")
    return verdict(runs, three), runs, three


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("root", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    try:
        res, runs, three = judge(a.root.expanduser())
    except Exception as exc:  # 도구 오류는 판정 못 함
        print(json.dumps({"tool_error": repr(exc)}))
        return EXIT["undecidable"]
    for r in runs:
        r.pop("row", None)
    out = {**res, "runs": runs, "three_runs": three, "eight_items": EIGHT}
    text = table(runs, res)
    (a.root.expanduser() / "cs_judge.md").write_text(text, encoding="utf-8")
    dest = a.json or a.root.expanduser() / "cs_judge.json"
    dest.write_text(json.dumps(out, indent=1, ensure_ascii=False), encoding="utf-8")
    print(text, end="")
    return EXIT[res["verdict"]]


if __name__ == "__main__":
    sys.exit(main())
