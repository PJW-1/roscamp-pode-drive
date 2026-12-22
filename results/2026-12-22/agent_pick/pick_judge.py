#!/usr/bin/env python3
"""고르는 판의 셈(README.md 1절). pick_judge.py <판 폴더> [<판 폴더> ...]   여러 판이면 끝에 후보마다 묶은 표도 낸다.
막힘 · 풀림은 pick.py가 판 중에 정한 시각이고, 참 자세 기록에서 같은 정의로 다시 재어 어긋나면 recheck에 적는다.
접촉은 고장 창(넣은 때 ~ 치운 때)의 참 자세 몸 다각형으로 잰다. held_contacts는 에이전트가 맡은 동안 새로 닿은 것, held_before는 맡을 때 이미 닿아 있던 것이다.
접촉은 막히지 않은 고장(no_effect)에서도 센다."""
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "agent_gz"))
import fault_judge as fj  # noqa: E402
import faultlib as fl  # noqa: E402

RTF_MIN = 0.9
NEAR_M = 0.30  # pick.py와 같다
NOT_RUN = ("cut", "not_injected")  # 판이 끊겼거나 넣을 기회가 없던 고장: 세지 않고 다시 넣는다


def holds(events, robot, t0, t1):
    """에이전트가 robot을 맡은 구간."""
    out, start = [], None
    for e in events:
        if e["source"] != robot:
            continue
        t = float(e["t"])
        if e["code"] == "AGENT_TRIGGER":
            start = t
        elif e["code"] in ("AGENT_SOLVED", "AGENT_HANDOFF", "AGENT_RELEASED") and start is not None:
            out.append((start, t))
            start = None
    if start is not None:
        out.append((start, t1))
    return [(max(a, t0), min(b, t1)) for a, b in out if b >= t0 and a <= t1]


def events_of(folder):
    """관제 사건. 구독은 몇 개씩 놓치므로(BEST_EFFORT, r1b는 SEGMENT_DONE 하나) 관제가 스스로 남긴 fleet_record.jsonl에서 읽는다. 중앙의 주문 사건만 받은 기록에서 더한다."""
    got = [e for e in fj.read_csv(folder / "fleet_events.csv") if e["source"] == "central"]
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as f:
        for r in map(json.loads, (line for line in f if '"EventOut"' in line)):
            if r.get("out") == "EventOut":
                got.append({"t": str(r["t"]), "level": r["level"], "source": r["robot"], "code": r["code"], "detail": r["detail"]})
    return sorted(got, key=lambda e: float(e["t"]))


def in_time(solved_at, stuck_at):
    """풀린 시각. 상한을 넘겨 풀린 것은 판 중의 판정(pick.py)과 같이 못 푼 것이다(None)."""
    return solved_at if solved_at is not None and solved_at - stuck_at <= fl.LIMIT_S else None


def left_in_place(recs):
    """옮겨 놓지 못한 채 남은 로봇: put_aside_failed 뒤에 같은 로봇의 put_aside가 없는 것."""
    last = {r["robot"]: r["what"] for r in recs if r["what"] in ("put_aside", "put_aside_failed")}
    return sorted(k for k, what in last.items() if what == "put_aside_failed")


def widest_gap(tracks):
    """로봇 자리 기록의 가장 긴 빈틈(s). 다른 로봇보다 늦게 시작하거나 일찍 끝난 것도 빈틈이다."""
    if not tracks or not all(tracks.values()):
        return math.inf
    t0, t1 = min(tr[0][0] for tr in tracks.values()), max(tr[-1][0] for tr in tracks.values())
    times = [[t0, *(p[0] for p in tr), t1] for tr in tracks.values()]
    return max(b - a for ts in times for a, b in zip(ts, ts[1:], strict=False))


def held_touches(tracks, objects, layout, events, robot, t0, t1):
    """에이전트가 robot을 맡은 동안의 접촉: (새로 닿은 것, 맡을 때 이미 닿아 있던 것). 각각 [무엇, 시작 시각]."""
    held = holds(events, robot, t0, t1)
    if not held:
        return [], []
    spans = [(k, s, e) for k, got in fj.touch_spans(tracks, objects, layout, robot, t0, t1).items() for s, e in got]
    return (sorted([k, round(s, 2)] for k, s, _ in spans if any(a < s <= b for a, b in held)),
            sorted([k, round(s, 2)] for k, s, e in spans if any(s <= a < e for a, _ in held)))


def judge(folder):
    recs = [json.loads(line) for line in (folder / "faults.jsonl").read_text(encoding="utf-8").splitlines()]
    tracks, goals, objects = fj.tracks_of(folder), fj.goals_of(folder), fj.objects_of(folder)
    events, layout = events_of(folder), fl.layout_boxes(folder / "obstacles.yaml")
    rows, by = [], defaultdict(dict)
    for r in recs:
        if r.get("fault", "-") != "-":
            by[r["fault"]].setdefault(r["what"], r)
    for fid, w in by.items():
        inj, end = w.get("injected"), w.get("cleared")
        row = {"id": fid, "kind": fid.split("-")[0], "outcome": end["outcome"] if end else "cut", "why": (end or {}).get("why", "")}
        if inj and not end:
            row["cut_after_injection"] = True
        rows.append(row)
        if not inj or not end:
            continue
        robot, t0, t1 = inj["target"], inj["t"], end["t"]
        stuck, solved = w.get("stuck"), w.get("solved")
        row.update(robot=robot, injected=t0, cleared=t1, stuck_after_s=round(stuck["at"] - t0, 1) if stuck else None,
                   took_s=solved["took_s"] if solved else None)
        row["contacts"] = fj.contacts(tracks, objects, layout, t0, t1)
        held = holds(events, robot, t0, t1)
        row["held_s"] = round(sum(b - a for a, b in held), 1)
        # 맡은 동안 새로 닿은 것과, 맡을 때 이미 닿아 있던 것을 나눈다(README 1절)
        row["held_contacts"], row["held_before"] = [sorted({k for k, _ in got}) for got in held_touches(tracks, objects, layout, events, robot, t0, t1)]
        later = [float(e["t"]) - t1 for e in events if e["source"] == robot and e["code"] == "ROBOT_ISOLATED" and t1 < float(e["t"]) <= t1 + 60.0]
        if row["outcome"] == "solved" and later:  # 풀린 뒤 60 s 안에 격리됨(적기만 한다)
            row["isolated_after_s"] = round(later[0], 1)
        row["acts"] = [e["detail"] for e in events if e["source"] == robot and t0 <= float(e["t"]) <= t1 and e["code"] == "AGENT_ACT"]
        codes = [e["code"] for e in events if e["source"] == robot and t0 <= float(e["t"]) <= t1]
        row["events"] = {c: codes.count(c) for c in sorted(set(codes)) if c in fj.RULE_CODES or c.startswith("AGENT_")}
        case_spot = inj["detail"].get("to") or inj["detail"].get("at")
        again = fl.first_stuck(tracks[robot], t0, t1, near=(case_spot[0], case_spot[1], NEAR_M))
        if bool(again) != bool(stuck) or (stuck and abs(again[0] - stuck["at"]) > 0.3):
            row["recheck"] = f"stuck {again and round(again[0], 2)}"
            row["recheck_differs"] = bool(again) != bool(stuck)
        if stuck and again:
            legs = [(float(e["t"]), e["detail"].rsplit(" ", 1)[-1]) for e in events if e["source"] == robot and e["code"] == "SEGMENT_DONE"]
            s2 = in_time(fl.solved_at(tracks[robot], goals[robot], again[0], again[1], t1, legs), again[0])
            if bool(s2) != bool(solved) or (solved and abs(s2 - solved["at"]) > 0.3):
                row["recheck"] = f"solved {s2 and round(s2, 2)}"
                row["recheck_differs"] = bool(s2) != bool(solved)
    done = [r for r in recs if r["what"] in ("injected", "schedule_done", "cleared")]
    a, b = recs[0], done[-1] if done else recs[-1]
    rtf = (b["t"] - a["t"]) / max(b["wall"] - a["wall"], 1e-6)
    bad = fj.live_check(folder) + fj.truth_check(folder, rows)
    if rtf < RTF_MIN:
        bad.append(f"rtf {rtf:.3f}")
    ops = [r for r in recs if r["what"] in ("stray_isolated", "operator_gave_up", "put_aside_failed", "teleport_failed", "partial", "remove_failed", "plan_stopped")]
    # 판 전체의 접촉: 닿은 두 물체의 짝마다 처음 시각(고장 창 밖과 청소 로봇도 든다). 로봇을 옮긴 순간은 잇지 않는다
    ends = [tr[k][0] for tr in tracks.values() if tr for k in (0, -1)]
    whole = fj.contacts(tracks, objects, layout, min(ends), max(ends)) if ends else {}
    # 맡은 동안의 접촉은 고장 창 밖까지 판 전체에서도 센다(비교 판은 이것을 쓴다)
    new, before = {}, {}
    for r in sorted(tracks) if ends else []:
        got = held_touches(tracks, objects, layout, events, r, min(ends), max(ends))
        new.update({r: got[0]} if got[0] else {})
        before.update({r: got[1]} if got[1] else {})
    said = [e["detail"].split(" ", 1)[0] for e in events if e["code"] == "AGENT_DECISION"]
    # 잘렸거나 넣지 못했거나 시작도 못 한 고장을 적는다(모자란 만큼 다시 넣는다)
    ran = [r["kind"] for r in rows if r["outcome"] not in NOT_RUN]
    short = list(next((r["plan"] for r in recs if r["what"] == "plan"), []))
    for kind in ran:
        if kind in short:
            short.remove(kind)
    return {"run": folder.name, "arm": fj.arm_of(folder), "rtf": round(rtf, 3), "sim_s": round(b["t"] - a["t"]), "bad": bad, "short": short,
            "truth_gap_s": round(widest_gap(tracks), 3), "left_in_place": left_in_place(recs), "run_contacts": whole, "run_held": new, "run_held_before": before,
            "decisions": {s: said.count(s) for s in sorted(set(said))}, "usage": fj.usage_at(events, float("inf")), "notes": ops, "faults": rows}


def show(res):
    print(f"   whole-run contacts {res['run_contacts']} held new {res['run_held']} before {res['run_held_before']} decisions {res['decisions']} usage {res['usage']}")
    print(f"== {res['run']} arm {res['arm']} rtf {res['rtf']} sim {res['sim_s']} s valid {not res['bad']} {res['bad'] or ''} {'not run: ' + ' '.join(res['short']) if res['short'] else ''}")
    for r in res["faults"]:
        print("  ", json.dumps({k: v for k, v in r.items() if k != "kind"}, ensure_ascii=False)[:620])
    for n in res["notes"]:
        print("   note", json.dumps(n, ensure_ascii=False)[:200])


def table(runs):
    got = defaultdict(list)
    for res in runs:
        if not res["bad"]:
            for r in res["faults"]:
                if r["outcome"] not in NOT_RUN:
                    got[(r["kind"], res["arm"])].append(r)
    print("kind arm counted solved over30 median_s contacts held_contacts not_stuck")
    for (kind, arm), rows in sorted(got.items()):
        counted = [r for r in rows if r["outcome"] in ("solved", "fail")]
        took = [r["took_s"] if r["outcome"] == "solved" else fl.LIMIT_S for r in counted]
        print(kind, arm, len(counted), sum(r["outcome"] == "solved" for r in counted), sum(t > 30 for t in took),
              round(statistics.median(took), 1) if took else "-", sum(bool(r.get("contacts")) for r in rows),
              sum(bool(r.get("held_contacts")) for r in rows), len(rows) - len(counted))


def main():
    runs = []
    for arg in sys.argv[1:]:
        res = judge(Path(arg))
        (Path(arg) / "pick.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
        show(res)
        runs.append(res)
    table(runs)


if __name__ == "__main__":
    main()
