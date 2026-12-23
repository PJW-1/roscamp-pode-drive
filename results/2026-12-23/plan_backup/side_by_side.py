#!/usr/bin/env python3
"""지난 비교 판(규칙 · 에이전트)과 "10 cm 후진" 칸을 나란히 놓는다(README.md 2절). 판정 식과 읽는 파일은 agent_gz/compare.py 그대로다.
side_by_side.py <지난 판들의 뿌리> <후진 판들의 뿌리> [후진 판 이름,...]   견줄 수 없으면 까닭을 찍고 exit 1"""
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / "2026-12-22/agent_gz"), str(HERE.parents[1] / "2026-12-22/agent_pick")]
import compare as cp  # noqa: E402
import fault_judge as fj  # noqa: E402
import faultlib as fl  # noqa: E402
import pick_judge as pj  # noqa: E402
from holdwatch import DONE, TAKEN  # noqa: E402
from lost_drive import lost  # noqa: E402

RULE, AGENT = [[f"{arm}{k}{n}" for n in "123" for k in "AB"] for arm in "RG"]
ON = re.compile(r"^plan_fail_backup_m: 0\.10?( |$)", re.M)
FAILED = ("GOAL_RETRY", "GOAL_FAILED", "ROBOT_ISOLATED", "PLAN_BACKUP")
SOLVED_M, CHECK_S = 0.25, 12.0  # 에이전트가 맡았다가 놓는 때와 같다(agent_solved_m · agent_verify_s)


def band(a, b):
    return 2.0 * math.sqrt(a + b)


def spans(events, track, robot):
    """후진을 시작한 때부터 막힌 자리에서 SOLVED_M 벗어나거나, 다음 실패가 나거나, 후진이 끝나고 CHECK_S가 지날 때까지."""
    mine = [(float(e["t"]), e["code"]) for e in events if e["source"] == robot]
    out = []
    for i, (t, code) in enumerate(mine):
        if code != "PLAN_BACKUP":
            continue
        end = next((u for u, c in mine[i + 1:] if c in ("PLAN_BACKUP_DONE", "PLAN_BACKUP_FAILED")), t) + CHECK_S
        end = min([end, *(u for u, c in mine[i + 1:] if c in FAILED)])
        at = min(track, key=lambda p: abs(p[0] - t))
        out.append((t, next((p[0] for p in track if t < p[0] < end and math.dist(p[1:3], at[1:3]) >= SOLVED_M), end)))
    return out


def moved_contacts(folder):
    """규칙이 로봇을 움직인 동안 새로 닿은 것(에이전트 칸의 "맡은 동안 새 접촉"과 같은 셈)과 후진 수."""
    tracks, objects = fj.tracks_of(folder), fj.objects_of(folder)
    events, layout = pj.events_of(folder), fl.layout_boxes(folder / "obstacles.yaml")
    new, count = [], {c: sum(e["code"] == c for e in events) for c in ("PLAN_BACKUP", "PLAN_BACKUP_DONE", "PLAN_BACKUP_FAILED")}
    t0, t1 = min(tr[0][0] for tr in tracks.values()), max(tr[-1][0] for tr in tracks.values())
    for robot in ("pode1", "pode2"):
        marks = [{"t": t, "source": robot, "code": c} for a, b in spans(events, tracks[robot], robot) for t, c in ((a, TAKEN), (b, DONE[0]))]
        new += [(robot, *got) for got in pj.held_touches(tracks, objects, layout, marks, robot, t0, t1)[0]]
    return new, count


def load(root, names):
    out = []
    for name in names:
        r = cp.load(root / name)
        r["lost"] = lost(root / name)
        r["on"] = bool(ON.search((root / name / "fleet_params.yaml").read_text(encoding="utf-8")))
        r["moved_new"], r["backs"] = moved_contacts(root / name)
        out.append(r)
    return out


def problems(rule, agent, back):
    """견줄 수 없는 까닭. 후진 칸은 빌드 이름만 다르고 도구 · 고장 차례는 규칙 칸과 같아야 한다."""
    out = cp.problems(rule, agent)
    out += [f"{r['name']} (back-up): {'; '.join(r['bad'])}" for r in back if r["bad"]]
    if len(back) != len(cp.CELLS) or {r["cell"] for r in back} != cp.CELLS:
        out.append("back-up: needs one valid run for each of A1..A3, B1..B3")
    if any(r["arm"] != "rule" or not r["on"] for r in back) or any(r["on"] for r in rule + agent):
        out.append("the back-up rule is not on in the back-up arm only")
    if len({r["same"][0] for r in back}) != 1 or {r["same"][1:] for r in back} != {r["same"][1:] for r in rule}:
        out.append("the tools differ, or the back-up runs differ in build")
    if any(not r["same"][0].startswith(rule[0]["same"][0] + "+plan_backup.patch(") for r in back):
        out.append("the back-up build is not the old build plus the rule")
    plans = {r["cell"]: r["plan"] for r in rule}
    out += [f"{r['name']}: faults {r['plan']}" for r in back if r["plan"] != plans.get(r["cell"])]
    return out


def totals(runs):
    faults = [f for r in runs for f in r["faults"]]
    return {"solved": sum(f["outcome"] == "solved" for f in faults), "counted": len(faults), "by_kind": cp.by_kind(runs),
            "contacts": sum(len(r["contacts"]) for r in runs), "isolated": sum(r["isolated"] for r in runs), "lost_drives": sum(len(r["lost"]) for r in runs)}


def against(back, other):
    """후진 칸과 다른 칸: 수마다 (후진, 상대, 폭, 말). 센 고장 수가 다르면 푼 수를 상대 칸에 맞춘다(compare.rate와 같다)."""
    out = {}
    for key, good in (("solved", 1), ("contacts", -1), ("isolated", -1), ("lost_drives", -1)):
        a, b = back[key], other[key]
        if key == "solved":
            a = a * other["counted"] / back["counted"] if back["counted"] else 0.0
        w = band(a, b)
        out[key] = {"back_up": round(a, 2), "other": b, "band": round(w, 2), "is": "same" if abs(a - b) <= w else "better" if (a - b) * good > 0 else "worse"}
    return out


def main():
    old, new = Path(sys.argv[1]).expanduser(), Path(sys.argv[2]).expanduser()
    names = sys.argv[3].split(",") if len(sys.argv) > 3 else RULE
    rule, agent, back = load(old, RULE), load(old, AGENT), load(new, names)
    cp.show(back)
    for r in back:
        print(f"{r['name']} back-ups {r['backs']} new contacts while it moved the robot {r['moved_new']}")
    for title, runs in (("rule", rule), ("agent", agent), ("back-up", back)):
        for r in runs:
            for robot, fid, a, b, m, cm, deg in r["lost"]:
                print(f"{title} {r['name']} {robot} after {fid}: {a:.1f} ~ {b:.1f} s, drove {m:.2f} m, off by up to {cm} cm {deg} deg")
        print("TOTAL", title, json.dumps(totals(runs)))
    why = problems(rule, agent, back)
    if why:
        print("NOT COMPARED", json.dumps(why, ensure_ascii=False))
        sys.exit(1)
    t = totals(back)
    print("VERDICT", json.dumps({"to_rule": against(t, totals(rule)), "to_agent": against(t, totals(agent)),
                                 "new_contacts_while_moving": [(r["name"], *c) for r in back for c in r["moved_new"]]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
