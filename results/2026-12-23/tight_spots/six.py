#!/usr/bin/env python3
"""10 cm 후진 + 위치 확인 6판을 지난 규칙 · 지난 AI · 지난 10 cm 후진 · 지금 AI 6판과 나란히 놓는다(README.md 1절). 셈은 plan_backup/side_by_side.py 그대로다.
six.py <지난 판들> <지난 후진 판들> <지금 AI 판들> <이번 판들>   이번 판이 모자라거나 도구가 다르면 까닭을 찍고 exit 1"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plan_backup"))
import side_by_side as sb  # noqa: E402

cp = sb.cp
BACK = ["RA1", "RB1", "RA2", "RB2", "RA3b", "RB3b"]


def last_valid(root, letter):
    """칸마다 유효한 판 이름 하나(무효면 b · c로 다시 돈 것)."""
    out = []
    for cell in ("A1", "B1", "A2", "B2", "A3", "B3"):
        names = [f"{letter}{cell}{again}" for again in ("", "b", "c") if (root / f"{letter}{cell}{again}/pick.json").exists()]
        out += [n for n in names if not cp.load(root / n)["bad"]][:1]
    return out


def main():
    old, back, ai, new = (Path(a).expanduser() for a in sys.argv[1:5])
    cols = {"지난 규칙": sb.load(old, sb.RULE), "지난 AI": sb.load(old, sb.AGENT), "지난 10 cm 후진": sb.load(back, BACK),
            "지금 AI": sb.load(ai, last_valid(ai, "G")), "이번 후진 + 위치 확인": sb.load(new, last_valid(new, "R"))}
    now = cols["이번 후진 + 위치 확인"]
    cp.show(now)
    for title, runs in cols.items():
        for r in runs:
            for robot, fid, a, b, m, cm, deg in r["lost"]:
                print(f"{title} {r['name']} {robot} after {fid}: {a:.1f} ~ {b:.1f} s, drove {m:.2f} m, off by up to {cm} cm {deg} deg")
    sums = {title: sb.totals(runs) for title, runs in cols.items()}
    for title, t in sums.items():
        print("TOTAL", title, "runs", len(cols[title]), json.dumps(t, ensure_ascii=False))
    moved = [(r["name"], *c) for r in now for c in r["moved_new"]]
    print("BACK-UPS", json.dumps({r["name"]: r["backs"] for r in now}), "new contacts while it moved the robot", moved)
    print("BUILD", sorted({r["same"][0] for r in now}))
    mine, why = sums["이번 후진 + 위치 확인"], []
    if len(now) != 6 or len({r["same"][0] for r in now}) != 1:
        why.append(f"{len(now)} valid runs, builds {sorted({r['same'][0] for r in now})}")
    if any(not r["on"] or r["arm"] != "rule" for r in now) or {r["same"][1:] for r in now} != {r["same"][1:] for r in cols["지난 규칙"]}:
        why.append("the rule is off, or the tools are not those of the earlier runs")
    plans = {r["cell"]: r["plan"] for r in cols["지난 규칙"]}
    why += [f"{r['name']}: faults {r['plan']}" for r in now if r["plan"] != plans.get(r["cell"])]
    if why:
        print("NOT COMPARED", json.dumps(why, ensure_ascii=False))
        sys.exit(1)
    to = {title: sb.against(mine, t) for title, t in sums.items() if title != "이번 후진 + 위치 확인" and t["counted"]}
    ok = to["지난 규칙"]["solved"]["is"] == "better" and not moved and to["지난 규칙"]["contacts"]["is"] != "worse"
    print("VERDICT", json.dumps({"pass": ok, **to}, ensure_ascii=False))


if __name__ == "__main__":
    main()
