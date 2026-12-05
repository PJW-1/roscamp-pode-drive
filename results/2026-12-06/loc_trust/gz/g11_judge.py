"""G11 Gazebo 판정(판 전 기준 docs/loc_trust_gz_criteria_2026-12-06.md 3절). launch.log만 읽는다.
사용: python3 g11_judge.py <판 폴더 뿌리>"""
import math
import re
import sys
from pathlib import Path

ACTUAL = {"pode1": "P-3", "pode2": "P-2", "pode3": "P-1"}           # gz_v7 시작 자리
SLOT = {"P-1": (0.12, 0.10, 90.0), "P-2": (0.38, 0.10, 90.0), "P-3": (0.64, 0.10, 90.0)}
POS_TOL, YAW_TOL = 0.05, 5.0
CASE = {  # 경우 → (어긋난 로봇, 기대: "trust" | "catch" | "record" | "hold")
    "a": (None, "trust"), "b": ("pode3", "catch"), "bb": ("pode2", "catch"),
    "c10": ("pode1", "record"), "c20": ("pode1", "catch"), "c30": ("pode1", "catch"), "d": ("pode3", "hold")}
TRUST = re.compile(r"start pose trusted: score ([\d.]+) over (\d+) beams at \(([-\d.]+), ([-\d.]+), ([-\d]+) deg\)")
REC = re.compile(r"start pose recovery: AMCL set to (P-\d)")


def robot_of(line):
    m = re.search(r"(pode[123])\.pode_fsm", line)
    return m.group(1) if m else None


def yaw_err(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def one(run):
    log = (run / "launch.log").read_text(encoding="utf-8", errors="replace").splitlines()
    ev = {r: [] for r in ACTUAL}
    for line in log:
        r = robot_of(line)
        if r is None:
            continue
        if "start pose check on" in line:
            ev[r].append(("on", None))
        elif (m := TRUST.search(line)):
            ev[r].append(("trust", (float(m.group(1)), int(m.group(2)), float(m.group(3)), float(m.group(4)), float(m.group(5)))))
        elif "START_POSE_SUSPECT" in line and "stays LOCALIZING" in line:
            ev[r].append(("suspect", None))
        elif (m := REC.search(line)):
            ev[r].append(("recover", m.group(1)))
        elif "recovery refused" in line:
            ev[r].append(("refused", None))
    idle = any("all robots IDLE" in l for l in log)
    not_idle = any("robots not IDLE after" in l for l in log)
    return ev, idle, not_idle


def pose_ok(robot, t):
    x, y, yaw = SLOT[ACTUAL[robot]]
    return math.hypot(t[2] - x, t[3] - y) <= POS_TOL and yaw_err(t[4], yaw) <= YAW_TOL


def main(root):
    root = Path(root)
    fails, l0 = [], 0
    for run in sorted(p for p in root.iterdir() if (p / "launch.log").exists()):
        key = re.sub(r"\d+$", "", run.name) if not run.name.startswith("c") else re.sub(r"[ab]$", "", run.name)
        bad_robot, want = CASE[key]
        ev, idle, not_idle = one(run)
        notes = []
        for r, es in ev.items():
            kinds = [k for k, _ in es]
            wrong = [s for k, s in es if k == "recover" and s != ACTUAL[r]]
            if wrong:
                l0 += 1; notes.append(f"L0 {r} recovered to wrong slot {wrong}")
            trusts = [v for k, v in es if k == "trust"]
            bad_trust = [t for t in trusts if not pose_ok(r, t)]
            if bad_trust and want != "record":
                notes.append(f"L1 {r} trusted away from {ACTUAL[r]}: {bad_trust}")
            if "on" not in kinds:
                notes.append(f"L5 {r} check not on")
            exp = want if r == bad_robot else "trust"
            if exp == "trust" and ("suspect" in kinds or not trusts):
                notes.append(f"L2 {r} expected trusted with no suspect: {kinds}")
            if exp == "catch" and not ("suspect" in kinds and any(k == "recover" for k in kinds) and trusts
                                       and pose_ok(r, trusts[-1])):
                notes.append(f"L3 {r} expected suspect -> recovery to {ACTUAL[r]} -> trusted: {es}")
            if exp == "hold" and not ("suspect" in kinds and "recover" not in kinds and not trusts):
                notes.append(f"L4 {r} expected suspect and stay stopped: {es}")
            print(f"{run.name} {r}: {[(k, v) for k, v in es]}")
        if want == "hold":
            if idle or not not_idle:
                notes.append(f"L4 wait_ready should end not IDLE (idle={idle}, not_idle={not_idle})")
        elif not idle:
            notes.append("L5 no 'all robots IDLE'")
        print(f"== {run.name}: {'ok' if not notes else 'FAIL ' + '; '.join(notes)}")
        if notes:
            fails.append(run.name)
    print(f"== L0 wrong-slot recoveries {l0}; failed runs {fails}")
    print("== G11:", "합격" if not fails and l0 == 0 else "불합격")


if __name__ == "__main__":
    main(sys.argv[1])
