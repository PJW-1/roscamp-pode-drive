#!/usr/bin/env python3
"""팀 dev G4(0.6절) 판정: 판 하나의 실패 까닭과 세 장면 종합.

  g4_judge.py run g4 <판 폴더> <도메인>   운반 왕복 한 판: verdict.json · dock.json · 시간 · 도메인
  g4_judge.py run h4 <판 폴더> <도메인>   H4 한 판: judge_one.jsonl(h4_judge.py 출력) · dock.json · 시간 · 도메인
      → JSON {"reasons": [...], "undetermined": null 또는 까닭}, 끝 코드 0(판정함), 2(이 도구 오류)
  g4_judge.py final <R>                 → R/g4_verdict.json, 끝 코드 0 지킴, 4 못 지킴, 3 판정 불가
      확인된 실패 항목이 하나라도 있으면 FAIL(다른 판이 판정 불가여도), 실패 없이 판정 불가가 있으면 UNDETERMINED
"""
import json
import sys
from pathlib import Path

G4_TIME_MAX = 235.8   # 운반 왕복 마지막 출고까지(창 3 기준 2절 224.6 x 1.05)
H4_O_IN_MAX = 95.8    # H4 청소 로봇 O_IN 앞 초(창 3 기준 2절 91.2 x 1.05)
# 12-12 11:45 사용자 지시: 시간 항목은 판정만 하고 멈춤 셈에서 빼되, O_IN 앞 청소 로봇이 191.6 s(= 95.8 x 2)를 넘으면
# 막힘으로 센다. 시간 항목(time:*)이 아니라 기능 항목이므로 같은 실패 두 번 멈춤과 병합 조건(h4_merge_gate.py)에 든다
H4_O_IN_BLOCKED = 191.6


def load(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def dock_reasons(d: Path, out: dict):
    j = load(d / "dock.json")
    if not isinstance(j, dict) or j.get("verdict") not in ("PASS", "FAIL"):
        out["undetermined"] = out["undetermined"] or "dock.json missing or not PASS/FAIL"
        return
    for k, v in (j.get("items") or {}).items():
        if v is False:
            out["reasons"].append("dock:" + k.split(" ")[0])


def run_g4(d: Path, dom: str) -> dict:
    out = {"reasons": [], "undetermined": None}
    if not (d / "DONE").is_file():
        return {**out, "undetermined": "no DONE (invalid 3 times or stopped)"}
    if f"ROS_DOMAIN_ID={dom}" not in (d / "env.txt").read_text(encoding="utf-8", errors="replace"):
        return {**out, "undetermined": f"env.txt does not show ROS_DOMAIN_ID={dom}"}
    v = load(d / "verdict.json")
    if not isinstance(v, dict) or v.get("verdict") not in ("PASS", "FAIL"):
        return {**out, "undetermined": "verdict.json missing or not PASS/FAIL"}
    for k, ok in (v.get("items") or {}).items():
        if ok is False:
            out["reasons"].append("g4:" + k.split(" ")[0])
        elif ok is not True:
            out["undetermined"] = f"item {k} not judged"
    if len(v.get("items") or {}) != 6:   # judge_gz.py 여섯 항목
        out["undetermined"] = out["undetermined"] or "verdict.json does not have the six judge_gz items"
    if v["verdict"] == "FAIL" and not out["reasons"]:
        out["reasons"].append("g4:verdict_FAIL")
    t = ((v.get("record") or {}).get("orders") or {}).get("duration_s")
    if not isinstance(t, (int, float)):
        out["undetermined"] = out["undetermined"] or "duration_s missing"
    elif t > G4_TIME_MAX:
        out["reasons"].append(f"time:duration_s>{G4_TIME_MAX}")
    out["duration_s"] = t
    dock_reasons(d, out)
    return out


def run_h4(d: Path, dom: str) -> dict:
    out = {"reasons": [], "undetermined": None}
    if not (d / "DONE").is_file():
        return {**out, "undetermined": "no DONE (invalid 3 times or stopped)"}
    meta = (d / "run_meta.txt").read_text(encoding="utf-8", errors="replace") if (d / "run_meta.txt").is_file() else ""
    if f"domain={dom} " not in meta:
        return {**out, "undetermined": f"run_meta.txt does not show domain={dom}"}
    try:
        lines = [json.loads(x) for x in (d / "judge_one.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    except (OSError, ValueError):
        lines = []
    if len(lines) < 2 or "invalid" in lines[0] or not lines[-1].get("summary"):
        return {**out, "undetermined": "judge_one.jsonl missing, invalid or without a summary line"}
    row, total = lines[0], lines[-1]
    items = total.get("items") or {}
    if total.get("verdict") not in ("pass", "fail") or not items:
        out["undetermined"] = f"h4 verdict {total.get('verdict')}"
    out["reasons"] += ["h4:" + k for k, v in items.items() if v is False]
    unknown = [k for k, v in items.items() if v is not True and v is not False]
    if unknown:  # h4_judge.py는 한 항목이 False면 다른 항목이 null이어도 fail을 낸다: 모르는 항목도 따로 본다
        out["undetermined"] = out["undetermined"] or "h4 items not judged: " + ",".join(unknown)
    t = row.get("cleaner_o_in_s")
    if not isinstance(t, (int, float)):
        out["undetermined"] = out["undetermined"] or "cleaner_o_in_s missing"
    elif t > H4_O_IN_MAX:
        out["reasons"].append(f"time:cleaner_o_in_s>{H4_O_IN_MAX}")
        if t > H4_O_IN_BLOCKED:
            out["reasons"].append(f"h4:cleaner_o_in_blocked_gt_{H4_O_IN_BLOCKED}")
    out["cleaner_o_in_s"] = t
    dock_reasons(d, out)
    return out


def final(r: Path, scenes: tuple = ("g4", "h4")) -> int:
    res = {"scenes": {}, "verdict": None, "scenes_run": list(scenes)}
    bad = und = False
    dirs_of = {"g4": [r / "g4" / f"run{i}" for i in (1, 2, 3)], "h4": [r / "h4" / f"{i}_on" for i in (1, 2, 3)]}
    for scene in scenes:
        dirs = dirs_of[scene]
        runs = []
        for d in dirs:
            j = load(d / "g4_run.json")
            if j is None:
                und = True
                runs.append({"run": d.name, "undetermined": "not run or not judged"})
                continue
            bad |= bool(j["reasons"])
            und |= bool(j["undetermined"])
            runs.append({"run": d.name, **j})
        res["scenes"][scene] = runs
    tot = None
    if "h4" in scenes:
      try:
        tot = [json.loads(x) for x in (r / "h4_judge_all.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()][-1]
      except (OSError, ValueError, IndexError):
        tot = None
    res["h4_three_runs"] = tot
    if "h4" not in scenes:
        pass
    elif not tot or tot.get("runs") != 3 or tot.get("verdict") not in ("pass", "fail"):
        und = True
    elif tot["verdict"] == "fail":
        bad = True
    res["verdict"] = "FAIL" if bad else "UNDETERMINED" if und else "PASS"
    (r / "g4_verdict.json").write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({"verdict": res["verdict"]}))
    return {"PASS": 0, "FAIL": 4}.get(res["verdict"], 3)


if __name__ == "__main__":
    try:
        if sys.argv[1] == "run":
            fn = {"g4": run_g4, "h4": run_h4}[sys.argv[2]]
            print(json.dumps(fn(Path(sys.argv[3]), sys.argv[4])))
            sys.exit(0)
        scenes = tuple(sys.argv[3].split()) if len(sys.argv) > 3 else ("g4", "h4")
        if not scenes or any(x not in ("g4", "h4") for x in scenes):
            raise ValueError(f"scenes must be g4 and/or h4: {scenes}")
        sys.exit(final(Path(sys.argv[2]), scenes))
    except Exception as exc:  # 이 도구의 오류는 판정 불가로 멈추게 한다
        print(json.dumps({"tool_error": repr(exc)}))
        sys.exit(2)
