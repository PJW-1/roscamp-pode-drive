#!/usr/bin/env python3
"""지금 코드의 AI 여섯 판을 지난 규칙 · 지난 AI · 10 cm 후진과 나란히 놓는다(README.md 2절). 판정 식과 읽는 파일은 agent_gz/compare.py, 위치 틀림은 lost_drive.py 그대로다.
side_by_side.py <지난 판들> <후진 판들> <지금 판들> [지금 판 이름,...]   견줄 수 없으면 까닭을 찍고 exit 1"""
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / "2026-12-22/agent_gz")]
import compare as cp  # noqa: E402
from budget import MIN_CALLS  # noqa: E402
from lost_drive import lost  # noqa: E402

RULE, AGENT = [[f"{arm}{k}{n}" for n in "123" for k in "AB"] for arm in "RG"]
BACK = ["RA1", "RB1", "RA2", "RB2", "RA3b", "RB3b"]
NOW_VALUES = {"agent_recovery": "true", "agent_timeout_s": "7.0", "agent_pose_fit": "0.18", "agent_rl_policy": '""', "agent_model": "claude-opus-5-5", "agent_effort": "low"}
SAID = re.compile(r"^(\w+) (\w+) .*? in ([0-9.]+) s, calls (\d+)(?:, (\w+))?")


def band(a, b):
    return 2.0 * math.sqrt(a + b)


def events(folder):
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as f:
        for r in map(json.loads, (line for line in f if '"EventOut"' in line)):
            if r.get("out") == "EventOut":
                yield float(r["t"]), r["robot"], r["code"], r["detail"]


def load(root, names):
    out = []
    for name in names:
        r, folder = cp.load(root / name), root / name
        r["lost"] = lost(folder)
        r["values"] = dict(re.findall(r"(?m)^(agent_\w+): (\S+)", (folder / "fleet_params.yaml").read_text(encoding="utf-8")))
        got = list(events(folder))
        r["pose"] = [e for e in got if e[2] == "AGENT_POSE"]
        r["cut"] = [e for e in got if e[2] == "ROBOT_ISOLATED"]
        r["said"] = [SAID.match(e[3]).groups() for e in got if e[2] == "AGENT_DECISION" and SAID.match(e[3])]
        r["solved_by"] = [e[3].split(" after")[0] for e in got if e[2] == "AGENT_SOLVED"]
        out.append(r)
    return out


def problems(rule, before, back, now):
    """셀 수 없는 까닭. 지금 칸의 빌드는 여섯 판이 같고, 도구 · 고장 차례는 네 칸이 모두 같아야 한다."""
    out = cp.problems(rule, before)
    out += [f"{r['name']}: {'; '.join(r['bad'])}" for r in back + now if r["bad"]]
    if len(now) != len(cp.CELLS) or {r["cell"] for r in now} != cp.CELLS or any(r["arm"] != "agent" for r in now):
        out.append("needs one valid agent run for each of A1..A3, B1..B3")
    if len({r["same"][0] for r in now}) != 1:
        out.append("the builds differ: " + str(sorted({r["same"][0] for r in now})))
    if {r["same"][1:] for r in now + back} != {r["same"][1:] for r in rule}:
        out.append("the tools are not those of the earlier runs")
    plans = {r["cell"]: r["plan"] for r in rule}
    out += [f"{r['name']}: faults {r['plan']}" for r in now + back if r["plan"] != plans.get(r["cell"])]
    out += [f"{r['name']}: asked no more than {r['values']['agent_call_cap']} times" for r in now if int(r["values"]["agent_call_cap"]) < MIN_CALLS]
    out += [f"{r['name']}: {k} is {r['values'].get(k)}, not {v}" for r in now for k, v in NOW_VALUES.items() if r["values"].get(k) != v]
    out += [f"{r['name']}: fake answers" for r in now if r["decisions"].get("fake") or r["usage"].get("fake_calls", 0)]
    return out


def totals(runs):
    faults = [f for r in runs for f in r["faults"]]
    return {"solved": sum(f["outcome"] == "solved" for f in faults), "counted": len(faults), "by_kind": cp.by_kind(runs),
            "contacts": sum(len(r["contacts"]) for r in runs), "held_new": sum(len(r["held"]) for r in runs), "isolated": sum(r["isolated"] for r in runs),
            "lost_drives": sum(len(r["lost"]) for r in runs), "shipped": sum(r["shipped"] for r in runs)}


def against(now, other):
    """지금 칸과 다른 칸: 수마다 (지금, 상대, 폭, 말). 센 고장 수가 다르면 푼 수를 상대 칸에 맞춘다(compare.rate와 같다)."""
    out = {}
    for key, good in (("solved", 1), ("contacts", -1), ("isolated", -1), ("lost_drives", -1)):
        a, b = now[key], other[key]
        if key == "solved":
            a = a * other["counted"] / now["counted"] if now["counted"] else 0.0
        w = band(a, b)
        out[key] = {"now": round(a, 2), "other": b, "band": round(w, 2), "is": "same" if abs(a - b) <= w else "better" if (a - b) * good > 0 else "worse"}
    return out


def verdict(t, rule):
    """지난 비교의 합격 기준 그대로: 푼 수가 규칙보다 나음, 맡은 동안 새 접촉 0, 판 전체 접촉이 규칙보다 많지 않음."""
    a = against(t, rule)
    return {"better_than_rule": a["solved"]["is"] == "better", "no_new_contact_while_held": t["held_new"] == 0, "contacts_ok": a["contacts"]["is"] != "worse"}


def main():
    old, back, new = (Path(a).expanduser() for a in sys.argv[1:4])
    names = sys.argv[4].split(",") if len(sys.argv) > 4 else AGENT
    cols = {"rule": load(old, RULE), "agent before": load(old, AGENT), "back up 10 cm": load(back, BACK), "agent now": load(new, names)}
    now = cols["agent now"]
    cp.show(now)
    for r in now:
        slow = [float(s[2]) for s in r["said"] if s[0] == "llm"]
        print(f"{r['name']} call cap {r['values'].get('agent_call_cap')} timeouts {r['usage'].get('timeouts', 0):g} budget stops {r['usage'].get('budget_stops', 0):g} "
              f"answers {len(slow)} of them over 5 s {sum(s > 5.0 for s in slow)} slowest {max(slow, default=0):.2f} s | chose {[s[1] for s in r['said']]} | solved by {r['solved_by']}")
        for t, robot, _, detail in r["pose"]:
            print(f"   {t:7.1f} {robot} pose: {detail}")
        for t, robot, _, detail in r["cut"]:
            print(f"   {t:7.1f} {robot} isolated: {detail}")
    for title, runs in cols.items():
        for r in runs:
            for robot, fid, a, b, m, cm, deg in r["lost"]:
                print(f"{title} {r['name']} {robot} after {fid}: {a:.1f} ~ {b:.1f} s, drove {m:.2f} m, off by up to {cm} cm {deg} deg")
    sums = {title: totals(runs) for title, runs in cols.items()}
    for title, t in sums.items():
        print("TOTAL", title, json.dumps(t))
    print("BUILD now", sorted({r["same"][0] for r in now}), "before", sorted({r["same"][0] for r in cols["rule"]}))
    why = problems(*cols.values())
    if why:
        print("NOT COMPARED", json.dumps(why, ensure_ascii=False))
        sys.exit(1)
    checks = verdict(sums["agent now"], sums["rule"])
    print("VERDICT", json.dumps({"pass": all(checks.values()), **checks, **{title: against(sums["agent now"], sums[title]) for title in list(cols)[:3]}}, ensure_ascii=False))


if __name__ == "__main__":
    main()
