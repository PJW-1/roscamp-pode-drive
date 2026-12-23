#!/usr/bin/env python3
"""새 자리의 셈(README.md 3 · 4절). 막힘 · 풀림 · 접촉은 agent_pick/pick_judge.py가 판마다 낸 pick.json, 위치 틀림은 plan_backup/lost_drive.py 그대로다.
judge4.py --why <판 폴더>            무효인 까닭 한 줄(유효하면 빈 줄 없음)
judge4.py --cap <판들의 뿌리> <yaml>  쓴 돈을 더해 다음 판의 요청 상한을 적는다. 다섯 번을 못 물으면 exit 8
judge4.py --screen <판들의 뿌리>      자리 확인 판의 표
judge4.py --four <판들의 뿌리>        네 칸의 표와 판정"""
import json
import math
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OLD = HERE.parents[1] / "2026-12-22"
sys.path[:0] = [str(HERE.parent / "agent_arm"), str(HERE.parent / "plan_backup"), str(HERE.parent / "agent_gz_now"), str(OLD / "agent_gz"), str(OLD / "agent_pick")]
from budget import MIN_CALLS, MISSED_USD, put_cap, spent  # noqa: E402
from check_run import check  # noqa: E402

LIMIT_USD, CAP = 1.5, 20  # 상한은 요청 하나가 낼 수 있는 가장 큰 돈(MISSED_USD 0.05)으로 정하므로, 한 판이 다 물어도 LIMIT_USD를 넘지 않는다
COUNTED = ("solved", "fail")
SPOILED = ("partial", "remove_failed", "plan_stopped", "operator_gave_up")
META = re.compile(r"^(\S+) kind \w layout (\d) arm (\w+) .*?built (\S+) script (\S+) pick (\S+) start")
ARMS = {"R": "rule", "K": "back", "M": "moves", "G": "agent"}
NAME = {"R": "지금 규칙", "K": "10 cm 후진", "M": "정해 둔 움직임", "G": "AI"}


def load(folder):
    pick = json.loads((folder / "pick.json").read_text(encoding="utf-8"))
    m = META.search((folder / "meta.txt").read_text(encoding="utf-8"))
    bad = list(pick["bad"])
    if not m:
        return {"name": folder.name, "bad": [*bad, "meta.txt has no pick run"]}
    if pick["truth_gap_s"] > 0.2:
        bad.append(f"truth gap {pick['truth_gap_s']} s")
    bad += [f"{r} was left where it failed" for r in pick["left_in_place"]]
    bad += [f"{f['id']} {f['recheck']} on the record, not {f['outcome']}" for f in pick["faults"] if f.get("recheck_differs")]
    bad += sorted({n["what"] for n in pick["notes"] if n["what"] in SPOILED}) + [f"{f['id']} cut after it was put in" for f in pick["faults"] if f.get("cut_after_injection")]
    if m[3] == "agent":
        rc, why = check(folder)
        bad += [why] if rc == 7 else []
    if m[3] == "moves" and set(pick["decisions"]) - {"rule"}:
        bad.append(f"the moves arm asked something else: {pick['decisions']}")
    return {"name": folder.name, "layout": m[2], "arm": m[3], "same": (m[4], m[5], m[6]), "bad": bad, "pick": pick, "folder": folder,
            "faults": [f for f in pick["faults"] if f["outcome"] in COUNTED], "others": [f"{f['id']} {f['outcome']}" for f in pick["faults"] if f["outcome"] not in COUNTED] + pick["short"]}


def valid(root, letters):
    """칸 글자로 시작하는 유효한 판들. 번호마다 하나뿐이어야 한다."""
    out = [load(p.parent) for p in sorted(root.glob("*/pick.json")) if re.fullmatch(rf"[{letters}][1-6][bc]?", p.parent.name)]
    return [r for r in out if not r["bad"]], [r for r in out if r["bad"]]


def cap(root, yaml):
    used = spent(root)
    calls = min(CAP, int((LIMIT_USD - used) / MISSED_USD + 1e-9))
    calls = calls if calls >= MIN_CALLS else 0
    put_cap(yaml, calls)
    print(f"spent {used:.3f} of {LIMIT_USD} USD, the next run may ask {calls} times")
    return 0 if calls else 8


def band(a, b):
    return 2.0 * math.sqrt(a + b)


def spots(runs):
    out = {}
    for f in (f for r in runs for f in r["faults"]):
        out.setdefault(f["id"].split("-")[0], []).append(f)
    return out


def rate(faults):
    return f"{sum(f['outcome'] == 'solved' for f in faults)}/{len(faults)}"


def screen(root):
    back, hand = [valid(root, x)[0] for x in "SH"]
    a, b = spots(back), spots(hand)
    for spot in sorted(set(a) | set(b)):
        r, h = a.get(spot, []), b.get(spot, [])
        stuck, out = sum(f["outcome"] == "fail" for f in r), sum(f["outcome"] == "solved" for f in h)
        touched = [f["id"] for f in h if f.get("held_contacts")]
        use = len(r) >= 2 and stuck >= 2 and out >= 2 and not touched
        print(f"{spot:3} 10 cm 후진이 못 풂 {stuck}/{len(r)}, 손으로 짠 움직임이 풂 {out}/{len(h)}, 그동안 새 접촉 {touched} -> {'쓴다' if use else '못 쓴다'}"
              f" | {[f.get('why') or f['took_s'] for f in r]} {[f.get('why') or f['took_s'] for f in h]}")


def totals(runs):
    from lost_drive import lost
    from side_by_side import moved_contacts
    faults = [f for r in runs for f in r["faults"]]
    took = [f["took_s"] if f["outcome"] == "solved" else 120.0 for f in faults]
    held = [(r["name"], *c) for r in runs for c in ([(k, *x) for k, got in r["pick"]["run_held"].items() for x in got] if r["arm"] != "back" else moved_contacts(r["folder"])[0])]
    acts = {}
    for f in faults:
        if f["outcome"] == "solved":
            key = f["acts"][-1].split(":")[0] if f.get("acts") else "-"
            acts[key] = acts.get(key, 0) + 1
    return {"runs": len(runs), "solved": sum(f["outcome"] == "solved" for f in faults), "counted": len(faults), "spots": {k: rate(v) for k, v in sorted(spots(runs).items())},
            "contacts": sum(len(r["pick"]["run_contacts"]) for r in runs), "new_while_moving": held, "isolated": sum(f.get("why") == "isolated" for f in faults),
            "lost_drives": sum(len(lost(r["folder"])) for r in runs), "median_s": round(statistics.median(took), 1) if took else None, "last_act": acts,
            "not_counted": [f"{r['name']} {o}" for r in runs for o in r["others"]]}


def against(a, b):
    """a 칸과 b 칸: 푼 수(센 수를 b에 맞춤)와 판 전체 접촉의 (a, b, 폭, 말)."""
    out = {}
    fit = a["solved"] * b["counted"] / a["counted"] if a["counted"] else 0.0
    for key, x, y, good in (("solved", fit, b["solved"], 1), ("contacts", a["contacts"], b["contacts"], -1)):
        w = band(x, y)
        out[key] = [round(x, 1), y, round(w, 1), "가를 수 없음" if abs(x - y) <= w else "나음" if (x - y) * good > 0 else "나쁨"]
    return out


def four(root):
    got, tools, short = {}, set(), []
    for x in ARMS:
        runs, bad = valid(root, x)
        for r in runs:
            print(r["name"], r["arm"], "배치", r["layout"], " ".join(f"{f['id']}={f['took_s'] if f['outcome'] == 'solved' else 'fail:' + f['why']}" for f in r["faults"]),
                  "| 접촉", r["pick"]["run_contacts"], "| 세지 않음", r["others"])
        for r in bad:
            print(r["name"], "무효:", "; ".join(r["bad"]))
        tools |= {r["same"] for r in runs}
        if len({r["name"][:2] for r in runs}) != 6 or len(runs) != 6 or any(r["arm"] != ARMS[x] for r in runs):
            short.append(f"{NAME[x]}: 유효한 판 {len(runs)}개")
        got[x] = totals(runs)
    for x, t in got.items():
        print("합", NAME[x], json.dumps(t, ensure_ascii=False))
    print(f"쓴 돈 {spent(root):.3f}달러")
    if len(tools) != 1:
        short.append(f"빌드나 도구가 다르다: {sorted(tools)}")
    if short:
        print("모자람", json.dumps(short, ensure_ascii=False))
    for a, b in (("K", "R"), ("M", "R"), ("G", "R"), ("M", "K"), ("G", "K"), ("G", "M")):
        if got[a]["counted"] and got[b]["counted"]:
            print("견줌", NAME[a], "대", NAME[b], json.dumps(against(got[a], got[b]), ensure_ascii=False))


def main():
    what, root = sys.argv[1], Path(sys.argv[2]).expanduser()
    if what == "--why":
        why = load(root)["bad"] if (root / "pick.json").exists() else ["no pick.json"]
        print("; ".join(why)) if why else None
    elif what == "--cap":
        sys.exit(cap(root, Path(sys.argv[3])))
    else:
        {"--screen": screen, "--four": four}[what](root)


if __name__ == "__main__":
    main()
