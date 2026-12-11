#!/usr/bin/env python3
"""팀 dev H4 3판(기록 문서 0.7절)의 main 병합 조건을 판정한다. 읽기만 한다.

병합 조건(12-12 02:40 사용자 미리 승인, 이 조건일 때만): H4 세 판 모두 기능 · 안전 항목을 지킨다.
- 판마다 `g4_judge.py run h4`의 결과(`h4/<n>_on/g4_run.json`)가 판정 불가가 아니고,
  실패 까닭이 시간 항목뿐이다(시간 항목: time:*, h4:cleaner_o_in_sum_le_274.5).
  판마다 결과에는 h4_judge.py 항목(출고 8/8, CLEAN_STUCK 0, 진열대 · 벽 틈 > 0, 판 전체 발자국 접촉 0,
  만남 판의 접촉 0 · 틈 > 3.4 cm, 모든 로봇 IDLE, pode_fsm 죽음 0)과 도크 D1 ~ D3(dock:*)이 들어 있다.
- 세 판 합 판정(`h4_judge_all.jsonl` 끝 줄)이 세 판을 셌고, 시간 항목을 뺀 항목이 모두 참이다.
시간 항목은 병합 조건이 아니다(판정 · 보고만 한다).

사용: h4_merge_gate.py <R> [--json <파일>]   끝 코드 0 병합 조건 채움, 4 못 채움, 3 판정 불가
"""
import json
import sys
from pathlib import Path

TIME_KEYS = ("cleaner_o_in_sum_le_274.5",)


def is_time(reason: str) -> bool:
    return reason.startswith("time:") or reason in tuple("h4:" + k for k in TIME_KEYS)


def gate(r: Path) -> dict:
    out = {"gate": None, "runs": [], "three_runs": None, "why": []}
    und = failed = False
    for i in (1, 2, 3):
        p = r / "h4" / f"{i}_on" / "g4_run.json"
        try:
            j = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            out["runs"].append({"run": i, "undetermined": "no g4_run.json"})
            out["why"].append(f"run {i}: not run or not judged")
            und = True
            continue
        reasons = j.get("reasons") or []
        bad = [k for k in reasons if not is_time(k)]
        out["runs"].append({"run": i, "undetermined": j.get("undetermined"), "functional_failures": bad,
                            "time_failures": [k for k in reasons if is_time(k)]})
        if j.get("undetermined"):
            out["why"].append(f"run {i}: undetermined ({j['undetermined']})")
            und = True
        if bad:
            out["why"].append(f"run {i}: " + ", ".join(bad))
            failed = True
    try:
        lines = (r / "h4_judge_all.jsonl").read_text(encoding="utf-8").splitlines()
        tot = [json.loads(x) for x in lines if x.strip()][-1]
    except (OSError, ValueError, IndexError):
        tot = None
    out["three_runs"] = tot
    if not tot or tot.get("runs") != 3 or not tot.get("items"):
        out["why"].append("three-run judge missing or not three runs")
        und = True
    else:
        items = {k: v for k, v in tot["items"].items() if k not in TIME_KEYS}
        false = [k for k, v in items.items() if v is False]
        unknown = [k for k, v in items.items() if v is not True and v is not False]
        if false:
            out["why"].append("three-run items false: " + ", ".join(false))
            failed = True
        if unknown:
            out["why"].append("three-run items not judged: " + ", ".join(unknown))
            und = True
    out["gate"] = "FAIL" if failed else "UNDETERMINED" if und else "PASS"
    return out


def main() -> int:
    r = Path(sys.argv[1])
    res = gate(r)
    if "--json" in sys.argv:
        Path(sys.argv[sys.argv.index("--json") + 1]).write_text(
            json.dumps(res, indent=1, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({"gate": res["gate"], "why": res["why"]}, ensure_ascii=False))
    return {"PASS": 0, "FAIL": 4}.get(res["gate"], 3)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:  # 도구 오류는 판정 불가
        print(json.dumps({"tool_error": repr(exc)}))
        sys.exit(3)
