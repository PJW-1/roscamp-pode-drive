#!/usr/bin/env python3
"""에이전트 칸 한 판을 세어도 되는지 본다(arm.sh). check_run.py <판 폴더>
exit 0 = 셈, 4 = 넣지 못한 고장이 있거나 가짜 응답이 섞여 세지 않음, 7 = API가 크레딧 · 키 때문에 거절함(배치를 멈춘다).
시한 넘김이나 다른 API 오류는 세지 않을 까닭이 아니다: 룰 복구가 이어받고 그대로 에이전트 칸의 결과다."""
import json
import re
import sys
from pathlib import Path

REFUSED = re.compile(r"credit balance|billing_error|authentication_error|invalid x-api-key|permission_error|error code: 40[123]\b", re.I)


def agent_events(folder):
    """관제가 남긴 AGENT_* 사건 (t, 로봇, 코드, 글)."""
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as f:
        for r in map(json.loads, (line for line in f if '"EventOut"' in line and '"AGENT_' in line)):
            if r.get("out") == "EventOut":
                yield float(r["t"]), r["robot"], r["code"], r["detail"]


def check(folder):
    events = list(agent_events(folder))
    refused = [e for e in events if e[2] in ("AGENT_DECISION", "AGENT_HANDOFF") and REFUSED.search(e[3])]
    if refused:
        return 7, f"API refused: {refused[0][3][:160]}"
    if not (folder / "pick.json").exists():
        return 4, "no pick.json"
    pick = json.loads((folder / "pick.json").read_text(encoding="utf-8"))
    if pick["short"]:
        return 4, f"not put in: {' '.join(pick['short'])}"
    if pick["decisions"].get("fake") or pick["usage"].get("fake_calls", 0):
        return 4, f"fake answers {pick['decisions']}"
    return 0, ""


def main():
    folder = Path(sys.argv[1])
    rc, why = check(folder)
    if (folder / "pick.json").exists():
        p = json.loads((folder / "pick.json").read_text(encoding="utf-8"))
        print(">>", p["run"], "rtf", p["rtf"], [(f["id"], f["outcome"], f.get("took_s"), f["why"]) for f in p["faults"]],
              "contacts", p["run_contacts"], "held", p["run_held"], "decisions", p["decisions"],
              "llm", int(p["usage"].get("calls", 0)), "usd", p["usage"].get("cost_usd", 0))
    for t, robot, code, detail in agent_events(folder):
        if code in ("AGENT_DECISION", "AGENT_HANDOFF", "AGENT_SOLVED"):
            print(f"   {t:7.1f} {robot} {code} {detail[:170]}")
    print(f"check {rc} {why}")
    sys.exit(rc)


if __name__ == "__main__":
    main()
