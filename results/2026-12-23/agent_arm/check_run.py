#!/usr/bin/env python3
"""비교 판 하나를 세어도 되는지 본다(arm.sh). check_run.py <판 폴더>
exit 0 = 셈(고장이 덜 들어간 판도 센다. 빠진 것은 찍기만 한다), 4 = 셈이 끝나지 않음(pick.json 없음, 다시 돈다), 7 = 다시 돌아도 같은 까닭이라 배치를 멈춤: API가 400 ~ 404로 거절했거나(크레딧 · 키 · 잘못된 요청) 가짜 응답이 섞임(키가 관제에 닿지 않음).
시한 넘김이나 다른 API 오류는 세지 않을 까닭이 아니다: 룰 복구가 이어받고 그대로 에이전트 칸의 결과다."""
import json
import re
import sys
from pathlib import Path

# 관제가 API 오류로 넘긴 글의 앞머리만 본다: "error: AuthenticationError: 401 invalid x-api-key ..."(12-23에 받은 글). 크레딧 부족은 400이다.
# 400 ~ 404는 다시 물어도 같은 답이라 판을 이어 갈 까닭이 없다. 모델이 쓴 글과 일시 오류(429 · 5xx)는 걸리지 않는다
REFUSED = re.compile(r"error: \w+: (?:Error code: )?40[0-4]\b")


def agent_events(folder):
    """관제가 남긴 AGENT_* 사건 (t, 로봇, 코드, 글)."""
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as f:
        for r in map(json.loads, (line for line in f if '"EventOut"' in line and '"AGENT_' in line)):
            if r.get("out") == "EventOut":
                yield float(r["t"]), r["robot"], r["code"], r["detail"]


def check(folder):
    events = list(agent_events(folder))
    refused = [e for e in events if e[2] == "AGENT_HANDOFF" and REFUSED.match(e[3])]
    if refused:
        return 7, f"API refused: {refused[0][3][:160]}"
    if not (folder / "pick.json").exists():
        return 4, "no pick.json"
    pick = json.loads((folder / "pick.json").read_text(encoding="utf-8"))
    if pick["decisions"].get("fake") or pick["usage"].get("fake_calls", 0):
        return 7, f"fake answers {pick['decisions']}"
    return 0, f"not put in: {' '.join(pick['short'])}" if pick["short"] else ""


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
