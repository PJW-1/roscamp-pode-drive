#!/usr/bin/env python3
"""out/*.json(replay_turn_stall.py 출력)을 보고서용 표로 만든다.

사용: python3 tables.py [out 폴더] > tables.md
판 이름: <입력>_<코드>. 입력 tf = TF로 다시 합친 자세(20 Hz), fsm = pode_fsm이 발행한 RobotState 자세(5 Hz).
코드 main = origin/main 5191b286, off = 이 브랜치 nav_turn_one_way=false, on = 이 브랜치 기본값.
"""
import datetime
import json
import sys
from pathlib import Path

TZ = datetime.timezone(datetime.timedelta(hours=9))


def kst(t):
    return datetime.datetime.fromtimestamp(t, TZ).strftime("%H:%M:%S.%f")[:-4]


def load(folder, name):
    return json.loads((folder / f"{name}.json").read_text())


def count(ev):
    return f"{sum(k == 'LOCAL_YIELD' for _, k in ev)}/{sum(k == 'BLOCKED' for _, k in ev)}"


def legs_of(run, mode):
    return [leg for leg in run["legs"] if leg["mode"] == mode]


def run_table(folder, src):
    m, o, n = (load(folder, f"{src}_{k}") for k in ("main", "off", "on"))
    same = [leg["replay"] for r in m["runs"] for leg in r["legs"]] == \
        [leg["replay"] for r in o["runs"] for leg in r["legs"]]
    print(f"### 입력 {src}: main과 off 같음 = {same}, tick {m['ticks']}개\n")
    print("| 판 | 로봇 | 방식 | 다리 | 기록 LY/BL | 전 LY/BL | 후 LY/BL |")
    print("|---|---|---|---|---|---|---|")
    tot = {"rec": [], "before": [], "after": []}
    for rm, rn in zip(m["runs"], n["runs"]):
        for mode in ("nav_goal", "nav2_direct"):
            lm, ln = legs_of(rm, mode), legs_of(rn, mode)
            if not lm:
                continue
            rec = [e for leg in lm for e in (leg["recorded"] or [])]
            before = [e for leg in lm for e in leg["replay"]]
            after = [e for leg in ln for e in leg["replay"]]
            shown = count(rec) if mode == "nav_goal" else "-"
            print(f"| {rm['run']} | {rm['robot']} | {mode} | {len(lm)} | {shown} | {count(before)} | {count(after)} |")
            if mode == "nav_goal":
                tot["rec"] += rec
                tot["before"] += before
                tot["after"] += after
    print(f"| nav_goal 합 | | | | {count(tot['rec'])} | {count(tot['before'])} | {count(tot['after'])} |\n")


def leg_table(folder, src):
    m, n = load(folder, f"{src}_main"), load(folder, f"{src}_on")
    print(f"### 입력 {src}: 다리별 사건(기록이 있거나 전후가 다른 다리)\n")
    print("| 판 | 로봇 | 방식 | 목표 | 기록 | 전 | 후 |")
    print("|---|---|---|---|---|---|---|")

    def fmt(ev):
        return ", ".join(f"{kst(t)} {'LY' if k == 'LOCAL_YIELD' else 'BL'}" for t, k in ev) or "-"
    for rm, rn in zip(m["runs"], n["runs"]):
        for lm, ln in zip(rm["legs"], rn["legs"]):
            rec = lm["recorded"] or []
            if lm["replay"] != ln["replay"] or rec:
                print(f"| {rm['run']} | {rm['robot']} | {lm['mode']} | {lm['target_id']} | {fmt(rec)} | "
                      f"{fmt(lm['replay'])} | {fmt(ln['replay'])} |")
    print()


def sens_table(folder):
    cols = [("off 0.048", "sens_off_0.048"), ("off 0.050", "tf_off"), ("off 0.052", "sens_off_0.052"),
            ("on 0.048", "sens_on_0.048"), ("on 0.050", "tf_on"), ("on 0.052", "sens_on_0.052")]
    data = {}
    for c, f in cols:
        d = load(folder, f)
        data[c] = {f"{r['run']} {r['robot']}": [e for leg in legs_of(r, "nav_goal") for e in leg["replay"]]
                   for r in d["runs"] if legs_of(r, "nav_goal")}
    print("### nav_progress_m 2 mm 흔들기(입력 tf, nav_goal 다리 LY/BL)\n")
    print("| 판 | " + " | ".join(c for c, _ in cols) + " |")
    print("|---|" + "---|" * len(cols))
    for run in data["off 0.050"]:
        print(f"| {run} | " + " | ".join(count(data[c][run]) for c, _ in cols) + " |")
    print("| 합 | " + " | ".join(count([e for v in data[c].values() for e in v]) for c, _ in cols) + " |\n")


def main():
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent / "out"
    for src in ("tf", "fsm"):
        run_table(folder, src)
    for src in ("tf", "fsm"):
        leg_table(folder, src)
    sens_table(folder)


if __name__ == "__main__":
    main()
