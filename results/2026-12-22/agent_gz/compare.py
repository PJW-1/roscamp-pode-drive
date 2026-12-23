#!/usr/bin/env python3
"""새 비교 판의 판정(README.md 8절). compare.py <판 폴더들의 뿌리> <룰 판 이름,...> <에이전트 판 이름,...>
판마다 pick.json(고장 · 맡은 동안 새 접촉 · 판 전체 접촉)과 verdict.json(주문 · 유효), meta.txt(종류 · 배치 · 칸 · 빌드)를 읽는다.
합격: (1) 에이전트가 푼 수가 룰보다 "같음" 폭 2·√(두 수의 합)을 넘게 많다 (2) 맡은 동안 새 접촉 0이고, 판 전체 접촉의 합이 룰보다 같은 식의 폭을 넘게 많지 않다.
고장이 덜 들어간 판도 들어간 고장은 모두 센다. 두 칸의 빌드와 도구는 예외 없이 같아야 한다. 풀린 시간은 적기만 한다."""
import json
import math
import re
import statistics
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[2] / "2026-12-23/agent_arm"))
from check_run import check  # noqa: E402

COUNTED = ("solved", "fail")
SPOILED = ("partial", "remove_failed", "plan_stopped", "operator_gave_up")  # 고장을 다 넣지 못했거나 치우지 못한 판: 뒤 고장의 조건이 달라진다
GAP_S = 0.2  # fault_judge.truth_check와 같다
META = re.compile(r"^(\S+) kind (\w) layout (\d) arm (\w+) .*?built (\S+) script (\S+) pick (\S+) cmp (\S+) start")
CELLS = {(k, n) for k in "AB" for n in "123"}


def load(folder):
    pick = json.loads((folder / "pick.json").read_text(encoding="utf-8"))
    verdict = json.loads((folder / "verdict.json").read_text(encoding="utf-8")) if (folder / "verdict.json").exists() else {"valid": False, "why": ["no verdict.json"]}
    m = META.search((folder / "meta.txt").read_text(encoding="utf-8"))
    if not m:
        raise SystemExit(f"{folder.name}: meta.txt is not from a comparison run")
    bad = [*pick["bad"], *([] if verdict["valid"] else verdict["why"] or ["not valid"])]
    if pick["truth_gap_s"] > GAP_S:  # 자리 기록이 빠진 사이의 접촉은 셀 수 없다(고장 창 밖까지 본다)
        bad.append(f"truth gap {pick['truth_gap_s']} s")
    bad += [f"{r} was left where it failed" for r in pick["left_in_place"]]
    bad += [f"{f['id']} {f['recheck']} on the record, not {f['outcome']}" for f in pick["faults"] if f.get("recheck_differs")]
    bad += sorted({n["what"] for n in pick["notes"] if n["what"] in SPOILED}) + [f"{f['id']} cut after it was put in" for f in pick["faults"] if f.get("cut_after_injection")]
    if m[4] == "agent":  # 키 · 크레딧 때문에 거절된 판은 무효다(다시 돌아도 같아 arm.sh는 거기서 멈춘다)
        rc, why = check(folder) if (folder / "fleet_record.jsonl").exists() else (7, "no fleet_record.jsonl")
        bad += [why] if rc == 7 else []
    return {"name": folder.name, "cell": (m[2], m[3]), "arm": m[4], "same": (m[5], m[6], m[7]), "plan": m[8], "bad": bad,
            "faults": [f for f in pick["faults"] if f["outcome"] in COUNTED], "others": [f"{f['id']} {f['outcome']}" for f in pick["faults"] if f["outcome"] not in COUNTED] + pick["short"],
            "contacts": pick["run_contacts"], "held": sorted((r, *c) for r, got in pick["run_held"].items() for c in got),
            "before": sorted((r, *c) for r, got in pick["run_held_before"].items() for c in got), "decisions": pick["decisions"], "usage": pick["usage"], "shipped": verdict.get("shipped"), "isolated": verdict.get("isolated")}


def problems(rule, agent):
    """비교할 수 없는 까닭 목록. 빌드 · 도구는 열두 판이 모두 같고, 고장 차례는 같은 종류 · 배치끼리 같아야 한다."""
    out = [f"{r['name']}: {'; '.join(r['bad'])}" for r in rule + agent if r["bad"]]
    for runs, arm in ((rule, "rule"), (agent, "agent")):
        out += [f"{r['name']} is arm {r['arm']}, not {arm}" for r in runs if r["arm"] != arm]
        if len(runs) != len(CELLS) or {r["cell"] for r in runs} != CELLS:
            out.append(f"{arm}: needs one valid run for each of A1..A3, B1..B3")
    if len({r["same"] for r in rule + agent}) != 1:
        out.append("the runs differ in build or tools: " + str(sorted({r["same"] for r in rule + agent})))
    plans = {r["cell"]: r["plan"] for r in rule}
    out += [f"{r['name']}: faults {r['plan']}, the rule run had {plans.get(r['cell'])}" for r in agent if r["plan"] != plans.get(r["cell"])]
    # 가짜 응답이 섞인 판은 에이전트의 성능이 아니다(사용자 지시 12-22)
    out += [f"{r['name']}: fake answers {r['decisions']}" for r in agent if r["decisions"].get("fake") or r["usage"].get("fake_calls", 0)]
    return out


def rate(rule, agent):
    """(룰 푼 수, 룰 센 수, 에이전트 푼 수, 에이전트 센 수, 룰 센 수에 맞춘 에이전트 푼 수, 같음 폭)."""
    (rs, rn), (gs, gn) = [(sum(f["outcome"] == "solved" for r in runs for f in r["faults"]), sum(len(r["faults"]) for r in runs)) for runs in (rule, agent)]
    fit = gs * rn / gn if gn else 0.0
    return rs, rn, gs, gn, fit, 2.0 * math.sqrt(rs + fit)


def by_kind(runs):
    """고장 종류마다 푼 수/센 수."""
    out = {}
    for f in (f for r in runs for f in r["faults"]):
        solved, n = out.get(f["id"].split("-")[0], (0, 0))
        out[f["id"].split("-")[0]] = (solved + (f["outcome"] == "solved"), n + 1)
    return {k: f"{s}/{n}" for k, (s, n) in sorted(out.items())}


def verdict(rule, agent):
    rs, rn, gs, gn, fit, band = rate(rule, agent)
    touched = [sum(len(r["contacts"]) for r in runs) for runs in (rule, agent)]
    held = [(r["name"], *h) for r in agent for h in r["held"]]
    better = rn > 0 and gn > 0 and fit - rs > band
    most = 2.0 * math.sqrt(sum(touched))
    calm = touched[1] - touched[0] <= most
    return {"solved": {"rule": f"{rs}/{rn}", "agent": f"{gs}/{gn}", "agent_fitted": round(fit, 2), "same_band": round(band, 2), "better": better},
            "by_kind": {"rule": by_kind(rule), "agent": by_kind(agent)},
            "contacts": {"held_new": held, "whole_rule": touched[0], "whole_agent": touched[1], "same_band": round(most, 2), "ok": not held and calm},
            "pass": better and not held and calm}


def show(runs):
    for r in runs:
        u = r["usage"]
        print(f"{r['name']:6} {r['arm']:5} {''.join(r['cell'])} solved {sum(f['outcome'] == 'solved' for f in r['faults'])}/{len(r['faults'])} "
              + " ".join(f"{f['id']}={f['took_s'] if f['outcome'] == 'solved' else 'fail:' + f['why']}" for f in r["faults"])
              + f" | whole {r['contacts']} held {r['held']} before {r['before']} | shipped {r['shipped']} isolated {r['isolated']} | not counted {r['others']}"
              + f" | decisions {r['decisions']} llm {int(u.get('calls', 0))} fake {int(u.get('fake_calls', 0))} usd {u.get('cost_usd', 0)}")
    took = [f["took_s"] if f["outcome"] == "solved" else 120.0 for r in runs for f in r["faults"]]
    print(f"  by kind {by_kind(runs)}, whole-run contacts {sum(len(r['contacts']) for r in runs)}")
    print(f"  time only recorded: median {round(statistics.median(took), 1) if took else '-'} s")


def main():
    if sys.argv[1] == "--why":  # arm.sh: 무효인 까닭만 한 줄로(유효하면 빈 줄 없음)
        folder = Path(sys.argv[2]) / sys.argv[3]
        why = load(folder)["bad"] if (folder / "pick.json").exists() else ["no pick.json"]
        print("; ".join(why)) if why else None
        return
    root, names = Path(sys.argv[1]), [a.split(",") for a in sys.argv[2:4]]
    rule, agent = [[load(root / n) for n in group] for group in (names + [[]])[:2]]
    show(rule)
    if not agent:
        return
    show(agent)
    why = problems(rule, agent)
    if why:
        print("NOT COMPARED", json.dumps(why, ensure_ascii=False))
        sys.exit(1)
    print("VERDICT", json.dumps(verdict(rule, agent), ensure_ascii=False))


if __name__ == "__main__":
    main()
