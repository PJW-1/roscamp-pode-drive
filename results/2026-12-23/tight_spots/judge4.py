#!/usr/bin/env python3
"""새 자리의 셈(README.md 3 · 4절). 막힘 · 풀림 · 접촉은 agent_pick/pick_judge.py가 판마다 낸 pick.json, 위치 틀림은 plan_backup/lost_drive.py 그대로다.
judge4.py --why <판 폴더>            무효인 까닭 한 줄(유효하면 빈 줄 없음)
judge4.py --cap <판들의 뿌리> <yaml>  쓴 돈을 더해 다음 판의 요청 상한을 적는다. 다섯 번을 못 물으면 exit 8
judge4.py --paid <판들의 뿌리>        쓴 돈(달러)
judge4.py --screen <판들의 뿌리>      자리 확인 판의 표
judge4.py --plan <확인 판들의 뿌리> <plan.txt> <쓸 plan>   확인을 통과하지 못한 자리를 뺀 고장 차례를 적는다. 남는 자리가 없으면 exit 1
judge4.py --four <판들의 뿌리> <확인 판들의 뿌리>   세 칸(R · M · G)의 표와 판정. 확인 판까지 빌드나 도구가 다르면 견주지 않고 exit 1
judge4.py --three <셋째 비교 판들의 뿌리> <확인 판들의 뿌리> <네 칸 판들의 뿌리>   ../backup_then_ai: 탈출 RL만 · 10 cm 후진 뒤 AI가 고름을 네 칸의 기록과 견준다
judge4.py --left <9판의 뿌리> <plan9.txt> <쓸 plan>   README 7절: 지금 규칙(R) 세 판에서 한 번이라도 스스로 빠져나온 자리를 뺀 고장 차례를 적는다. 남는 자리가 없으면 exit 1, 유효한 R이 세 판이 아니면 exit 4
judge4.py --nine <9판의 뿌리>        지금 규칙 · 탈출 RL만 · 10 cm 후진 뒤 AI가 고름의 표와 판정
judge4.py --check <점검 판의 뿌리>   README 8절: 본 판 전 점검(손 답이 푸나 · 규칙은 못 푸나 · 위치가 맞을 때 의심이 꺼지나 · 적용된 값). 어긋나면 exit 1
judge4.py --redo <6판의 뿌리>        README 8절: 지금 규칙과 10 cm 후진 뒤 AI가 고름의 표와 판정
12-24 오후부터는 스캔 거르개를 끄고 시한 12 s인 판만 유효하다: 그 앞의 판은 그때 커밋(b260eddee)의 이 파일로 읽는다.
점검 2회차까지의 판(agent_touch가 없던 때)은 3a512473f의 이 파일로 읽는다
12-26에 기본 모델이 claude-opus-5-6이 됐다: claude-opus-5-5로 돈 판은 e3634962f의 이 파일로 읽는다"""
import csv
import json
import math
import os
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OLD = HERE.parents[1] / "2026-12-22"
sys.path[:0] = [str(HERE.parent / "agent_arm"), str(HERE.parent / "plan_backup"), str(HERE.parent / "agent_gz_now"), str(OLD / "agent_gz"), str(OLD / "agent_pick")]
from budget import MIN_CALLS, put_cap, spent  # noqa: E402
from check_run import REFUSED, agent_events, check  # noqa: E402

LIMIT_USD, CAP = 1.5, 20
SMOKE = Path("~/gz_runs/tightsmoke").expanduser()  # 세지 않는 시험 판. 쓴 돈은 셋째 비교에 넣는다
ASK_USD = 0.12  # 다음 판의 요청 하나에 잡는 돈: 답이 상한(4,096토큰)까지 차고 글이 9,000토큰이어도 안 넘는다(12-28 전에는 2,048토큰에 0.08, 12-26 전에는 1,024토큰에 0.06). 지난 물음 101번에서 가장 비싼 것은 0.027이었다
COUNTED = ("solved", "fail")
SPOILED = ("partial", "remove_failed", "plan_stopped", "operator_gave_up")
META = re.compile(r"^(\S+) kind \w layout (\d) arm (\w+) .*?built (\S+) script (\S+) pick (\S+) start")
ARMS = {"R": "rule", "M": "moves", "G": "agent"}
MORE = {"E": "rl", "C": "choose"}
NINE = {"R": "rule", **MORE}  # 칸마다 세 판(12-24에 사용자가 다시 줄인 9판)
RUNS = {"R": 3, "M": 3, "G": 6, "E": 6, "C": 6}  # 12-24에 사용자가 줄인 판 수. K(10 cm 후진) 칸은 돌리지 않는다
LETTERS = {**ARMS, **MORE, "K": "back", "S": "back", "H": "hand"}  # 판 이름의 첫 글자
ASKS = ("agent", "choose")  # 모델에 묻는 칸
# 칸마다 관제가 실제로 읽은 값(판 폴더의 fleet_params.yaml). 다르면 그 칸이 아니다
SWITCH_KEYS = ("plan_fail_backup_m", "agent_recovery", "agent_by_rule", "agent_back_first_m", "agent_rl_only", "agent_rl_policy", "agent_touch")
SWITCHES = {"rule": ("0", "false", "false", "0", "false", '""', "false"), "back": ("0.10", "false", "false", "0", "false", '""', "false"),
            "moves": ("0", "true", "true", "0", "false", '""', "false"), "agent": ("0", "true", "false", "0", "false", '""', "false"),
            "hand": ("0", "true", "false", "0", "false", '""', "true"), "rl": ("0", "true", "false", "0", "true", "store_arena_escape_E1", "false"),
            "choose": ("0", "true", "false", "0.10", "false", "store_arena_escape_E1", "true")}
AI_VALUES = {"agent_timeout_s": "12.0", "agent_pose_fit": "0.18", "agent_model": "claude-opus-5-6", "agent_effort": "low", "agent_fake": "false"}
LIVE = ("progress_checker.plugin", "progress_checker.movement_time_allowance", "GridBased.plugin", "GridBased.cost_travel_multiplier")
NAME = {"R": "지금 규칙", "K": "10 cm 후진", "M": "정해 둔 움직임", "G": "AI", "E": "탈출 RL만", "C": "후진 뒤 AI가 고름"}


def unrecorded(folder):
    """실제로 뜬 값이 적히지 않은 것. fault_judge.py는 규칙 칸(rule · back)에서 이것을 보지 않아, 일찍 끝난 판이 다른 칸에서만 무효가 됐다(12-24 시험 판)."""
    f = folder / "live_params.txt"
    seen = {(p[0], p[2]) for p in (line.split() for line in f.read_text(encoding="utf-8").splitlines()) if len(p) > 3} if f.exists() else set()
    return [f"live {r} {k} not recorded" for r in ("pode1", "pode2") for k in LIVE if (r, k) not in seen]


def filtered(folder):
    """스캔 거르개가 떴거나, 떴는지 적히지 않은 것(run.sh의 applied.txt)."""
    f = folder / "applied.txt"
    got = re.search(r"(?m)^scan_filter_nodes (\d+)$", f.read_text(encoding="utf-8")) if f.exists() else None
    return [] if got and got[1] == "0" else [f"scan filter nodes: {got[1] if got else 'not recorded'}"]


def load(folder):
    pick = json.loads((folder / "pick.json").read_text(encoding="utf-8"))
    m = META.search((folder / "meta.txt").read_text(encoding="utf-8"))
    bad = list(pick["bad"])
    if not m:
        return {"name": folder.name, "bad": [*bad, "meta.txt has no pick run"]}
    values = dict(re.findall(r"(?m)^(\w+): (\S+)", (folder / "fleet_params.yaml").read_text(encoding="utf-8")))
    got = tuple(values.get(k) for k in SWITCH_KEYS)
    bad += [f"arm {m[3]} ran with {dict(zip(SWITCH_KEYS, got, strict=True))}"] if got != SWITCHES.get(m[3]) else []
    bad += [f"{k} is {values.get(k)}, not {v}" for k, v in AI_VALUES.items() if m[3] in ASKS and values.get(k) != v]
    x, n = folder.name[0], int(folder.name[1])
    if m[3] != LETTERS[x] or int(m[2]) != (n - 1) % 3 + 1:
        bad.append(f"{folder.name} ran arm {m[3]} in layout {m[2]}")
    if pick["truth_gap_s"] > 0.2:
        bad.append(f"truth gap {pick['truth_gap_s']} s")
    bad += [f"{r} was left where it failed" for r in pick["left_in_place"]]
    bad += [f"{f['id']} {f['recheck']} on the record, not {f['outcome']}" for f in pick["faults"] if f.get("recheck_differs")]
    bad += sorted({n["what"] for n in pick["notes"] if n["what"] in SPOILED}) + [f"{f['id']} cut after it was put in" for f in pick["faults"] if f.get("cut_after_injection")]
    bad += unrecorded(folder) if m[3] in ("rule", "back") else []
    bad += filtered(folder)
    if m[3] in ASKS:
        rc, why = check(folder)
        bad += [why] if rc == 7 else []
        # choose 칸은 거절당한 뒤 탈출 RL을 바로 쓰면 넘김이 남지 않는다: 그 결정 글에서 찾는다
        bad += [f"API refused: {e[3][:160]}" for e in agent_events(folder) if e[2] == "AGENT_DECISION" and e[3].startswith("rule rl_escape") and REFUSED.search(e[3])][:1]
    if m[3] in ("moves", "rl") and set(pick["decisions"]) - {"rule"}:
        bad.append(f"the {m[3]} arm asked something else: {pick['decisions']}")
    return {"name": folder.name, "layout": m[2], "arm": m[3], "same": (m[4], m[5], m[6]), "bad": bad, "pick": pick, "folder": folder,
            "faults": [f for f in pick["faults"] if f["outcome"] in COUNTED], "others": [f"{f['id']} {f['outcome']}" for f in pick["faults"] if f["outcome"] not in COUNTED] + pick["short"]}


def valid(root, letters):
    """칸 글자로 시작하는 (유효한 판, 무효인 판). 같은 번호에서는 처음 유효한 것 하나만 센다."""
    good, bad = {}, []
    for r in (load(p.parent) for p in sorted(root.glob("*/pick.json")) if re.fullmatch(rf"[{letters}][1-6][bc]?", p.parent.name)):
        bad.append(r) if r["bad"] else good.setdefault(r["name"][:2], r)
    return list(good.values()), bad


def paid(root):
    """쓴 돈. budget.spent에, 관제가 먼저 기다리기를 그만둬 요금이 안 적힌 물음을 하나에 ASK_USD로 더한다."""
    late = sum("no answer from the advisor" in e[3] or "the answer came after" in e[3]
               for f in root.glob("*/fleet_record.jsonl") for e in agent_events(f.parent) if e[2] in ("AGENT_DECISION", "AGENT_HANDOFF"))
    return spent(root) + ASK_USD * late


def cap(root, yaml):
    used = paid(root) + float(os.environ.get("PAID_BEFORE", 0))  # 세지 않는 시험 판에서 쓴 돈도 상한에 넣는다
    limit = float(os.environ.get("LIMIT_USD", LIMIT_USD))  # 9판은 1달러(spots.sh nine)
    calls = min(CAP, int((limit - used) / ASK_USD + 1e-9))
    calls = calls if calls >= MIN_CALLS else 0
    put_cap(yaml, calls)
    print(f"spent {used:.3f} of {limit} USD, the next run may ask {calls} times")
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
    """확인 판의 표를 찍고, 쓸 수 있는 자리들을 돌려준다."""
    back, hand = [valid(root, x)[0] for x in "SH"]
    a, b, fine = spots(back), spots(hand), set()
    tools = {r["same"] for r in back + hand}
    if len(tools) > 1:
        print("빌드나 도구가 다르다", sorted(tools))
        return fine
    for spot in sorted(set(a) | set(b)):
        r, h = a.get(spot, []), b.get(spot, [])
        stuck, out = sum(f["outcome"] == "fail" for f in r), sum(f["outcome"] == "solved" for f in h)
        touched = [f["id"] for f in h if f.get("held_contacts")]
        use = len(r) >= 2 and stuck >= 2 and out >= 2 and not touched
        fine |= {spot} if use else set()
        print(f"{spot:3} 10 cm 후진이 못 풂 {stuck}/{len(r)}, 손으로 짠 움직임이 풂 {out}/{len(h)}, 그동안 새 접촉 {touched} -> {'쓴다' if use else '못 쓴다'}"
              f" | {[f.get('why') or f['took_s'] for f in r]} {[f.get('why') or f['took_s'] for f in h]}")
    return fine


def extra(runs):
    """판의 기록에서 다시 세는 둘: 로봇을 움직인 동안 새로 난 접촉과, 위치를 잘못 안 채 달린 횟수."""
    from lost_drive import lost
    from side_by_side import moved_contacts
    return {"new_while_moving": [(r["name"], *c) for r in runs for c in ([(k, *x) for k, got in r["pick"]["run_held"].items() for x in got] if r["arm"] != "back" else moved_contacts(r["folder"])[0])],
            "lost_drives": sum(len(lost(r["folder"])) for r in runs)}


def totals(runs):
    faults = [f for r in runs for f in r["faults"]]
    took = [f["took_s"] if f["outcome"] == "solved" else 120.0 for f in faults]
    acts = {}
    for f in faults:
        if f["outcome"] == "solved":
            did = [a for a in f.get("acts") or [] if acted(a)]
            key = did[-1].split(":")[0] if did else "-"
            acts[key] = acts.get(key, 0) + 1
    return {"runs": len(runs), "solved": sum(f["outcome"] == "solved" for f in faults), "counted": len(faults), "spots": {k: rate(v) for k, v in sorted(spots(runs).items())},
            "contacts": sum(len(r["pick"]["run_contacts"]) for r in runs), "isolated": sum(f.get("why") == "isolated" for f in faults), **extra(runs),
            "median_s": round(statistics.median(took), 1) if took else None, "last_act": acts,
            "not_counted": [f"{r['name']} {o}" for r in runs for o in r["others"]]}


def steps(folder, f):
    """이 막힘 동안 그 로봇의 [(막힌 뒤 s, 사건, 글)]: 무엇을 왜 골랐고 무엇을 했나."""
    return [(round(t - f["injected"], 1), code[6:], said) for t, robot, code, said in agent_events(folder)
            if robot == f.get("robot") and f["injected"] <= t <= f["cleared"] and code in ("AGENT_DECISION", "AGENT_REFUSED", "AGENT_ACT", "AGENT_RETRY", "AGENT_SOLVED", "AGENT_HANDOFF")]


def acted(said):
    """AGENT_ACT 가운데 정말 한 행동인가. 못 한 후진과 지금 맞지 않는 기억도 같은 이름으로 적힌다."""
    return not said.startswith("no ") and "does not fit now" not in said


def stage(did):
    """마지막에 로봇을 맡고 있던 쪽: 지금 규칙 | 먼저 한 후진 | 탈출 RL(관제가 바로 씀) | AI <도구>."""
    last = next((s for s in reversed(did) if s[1] == "HANDOFF" or s[1] == "ACT" and acted(s[2])), None)
    if last is None or last[1] == "HANDOFF":
        return "지금 규칙(넘긴 뒤)" if last else "지금 규칙"
    who, tool = last[2].split()[:2]
    return {"back_up": "먼저 한 후진", "rl_escape": "탈출 RL(관제가 바로 씀)"}.get(tool, tool) if who == "rule" else f"AI {tool}"


def story(runs):
    """막힘마다 풀었거나 못 푼 단계와, 고른 것 · 까닭을 차례로 찍는다."""
    ends = {}
    for r in runs:
        for f in r["faults"]:
            did = steps(r["folder"], f)
            key = (stage(did), f["outcome"])
            ends[key] = ends.get(key, 0) + 1
            print(f"  {r['name']} {f['id']} {f['outcome']} {f.get('took_s') or f.get('why')} s 접촉 {f.get('contacts') or '없음'} <- {key[0]}")
            for t, code, said in did:
                print(f"     {t:6.1f} {code} {said}")
    print("  끝낸 단계", {f"{a} {b}": n for (a, b), n in sorted(ends.items())})


def against(a, b):
    """a 칸과 b 칸: 푼 수와 판 전체 접촉의 (a, b, 폭, 말). 센 수가 다르면 비율로 맞추되, 줄이기와 늘리기 가운데 합격이 더 어려운 쪽으로 한다:
    푼 수는 적게 센 쪽에 맞춰 줄이고(폭 안에 들기 쉬움), 접촉은 많이 돈 쪽에 맞춰 늘린다(폭을 넘기 쉬움)."""
    out, few, many = {}, min(a["counted"], b["counted"]), max(a["runs"], b["runs"])
    for key, x, y, good in (("solved", *(t["solved"] * few / t["counted"] for t in (a, b)), 1), ("contacts", *(t["contacts"] * many / t["runs"] for t in (a, b)), -1)):
        w = band(x, y)
        out[key] = [round(x, 1), round(y, 1), round(w, 1), "가를 수 없음" if abs(x - y) <= w else "나음" if (x - y) * good > 0 else "나쁨"]
    return out


def passed(t, rule):
    """README 4절의 합격: 푼 수가 지금 규칙보다 나음, 로봇을 움직인 동안 새 접촉 0, 판 전체 접촉이 지금 규칙보다 많지 않음."""
    a = against(t, rule)
    return {"푼 수가 나음": a["solved"][3] == "나음", "움직인 동안 새 접촉 0": not t["new_while_moving"], "판 전체 접촉이 많지 않음": a["contacts"][3] != "나쁨"}


def arms_of(root, arms, screen_root, want=RUNS, keep=None, kept="R"):
    """칸마다의 셈을 찍고 (셈, 빌드 · 도구 묶음)을 돌려준다. 빌드 · 도구에는 확인 판의 것도 든다(확인 판이 없으면 None). keep을 주면 kept에 든 칸은 그 자리만 센다."""
    got, tools, short = {}, {r["same"] for r in valid(screen_root, "SH")[0]} if screen_root else set(), []
    for x, arm in arms.items():
        runs, bad = valid(root, x)
        for r in runs:
            print(r["name"], r["arm"], "배치", r["layout"], " ".join(f"{f['id']}={f['took_s'] if f['outcome'] == 'solved' else 'fail:' + f['why']}" for f in r["faults"]),
                  "| 접촉", r["pick"]["run_contacts"], "| 세지 않음", r["others"])
        for r in bad:
            print(r["name"], "무효:", "; ".join(r["bad"]))
        tools |= {r["same"] for r in runs}
        if len(runs) != want[x] or any(r["arm"] != arm for r in runs):
            short.append(f"{NAME[x]}: 유효한 판 {len(runs)}개, 정한 것은 {want[x]}개")
        got[x] = totals(only(runs, keep, whole=x != "R") if keep is not None and x in kept else runs)
    for x, t in got.items():
        print("합", NAME[x], json.dumps(t, ensure_ascii=False))
    print(f"쓴 돈 {paid(root):.3f}달러")
    print("돌리지 않음: 10 cm 후진(K) 칸") if arms is ARMS else None
    if short:
        print("모자람", json.dumps(short, ensure_ascii=False))
    return got, tools


def compare(got, tools, judged, pairs, fine):
    """fine은 견주어도 되는 자리들."""
    unchecked = {s for t in got.values() for s in t["spots"]} - fine
    if unchecked:
        print("견주지 않음: 확인을 통과하지 못한 자리가 들어 있다", sorted(unchecked))
        return 1
    if len(tools) != 1:
        print("견주지 않음: 빌드나 도구가 다르다", sorted(tools))
        return 1
    for x in judged:
        if got[x]["counted"] and got["R"]["counted"]:
            checks = passed(got[x], got["R"])
            print("판정", NAME[x], "합격" if all(checks.values()) else "불합격", json.dumps(checks, ensure_ascii=False))
    for a, b in pairs:
        if got[a]["counted"] and got[b]["counted"]:
            print("견줌", NAME[a], "대", NAME[b], json.dumps(against(got[a], got[b]), ensure_ascii=False))
    return 0


def four(root, screen_root):
    return compare(*arms_of(root, ARMS, screen_root), "MG", ("MR", "GR", "GM"), screen(screen_root))


def three(root, screen_root, four_root):
    old, tools = arms_of(four_root, ARMS, screen_root)
    new, more = arms_of(root, MORE, screen_root)
    print(f"시험 판에서 쓴 돈 {paid(SMOKE):.3f}달러, 상한에 견줄 합 {paid(root) + paid(SMOKE):.3f}달러")
    for x, where in (("E", root), ("G", four_root), ("C", root)):
        print("고른 것과 까닭:", NAME[x])
        story(valid(where, x)[0])
    return compare({**old, **new}, tools | more, "EC", ("ER", "CR", "CG", "CE", "GE", "CM"), screen(screen_root))


def stuck_spots(runs):
    """README 7절: (지금 규칙이 못 빠져나온 자리, 한 번이라도 스스로 빠져나온 자리). 넣은 뒤 30 s 안에 멈춰 서지 않은 것(no_effect)도 빠져나온 것이다."""
    faults = [(f["id"].split("-")[0], f["outcome"]) for r in runs for f in r["pick"]["faults"]]
    out = {k for k, how in faults if how in ("solved", "no_effect")}
    return {k for k, how in faults if how == "fail"} - out, out


def only(runs, keep, whole=False):
    """keep에 든 자리만 센 판들. 뺀 자리의 고장 창에서 처음 난 접촉은, 남긴 자리의 창에서도 나지 않았으면 판 전체 접촉에서 뺀다.
    whole이면 접촉은 빼지 않는다(다시 도는 6판의 AI 칸: 합격이 더 어려운 쪽)."""
    out = []
    for r in runs:
        gone, kept = [[f for f in r["pick"]["faults"] if (f["id"].split("-")[0] in keep) is x] for x in (False, True)]
        there = {k for f in kept for k in f.get("contacts") or {}}
        hits = {k: t for k, t in r["pick"]["run_contacts"].items() if whole or k in there or not any(f["injected"] <= t <= f["cleared"] for f in gone if "cleared" in f)}
        out.append({**r, "faults": [f for f in r["faults"] if f in kept], "pick": {**r["pick"], "run_contacts": hits}})
    return out


def left(root, plan, used):
    runs, bad = valid(root, "R")
    if len(runs) != 3:
        print(f"지금 규칙의 유효한 판이 {len(runs)}개다(정한 것은 3개)", [(r["name"], r["bad"]) for r in bad])
        return 4
    keep, out = stuck_spots(runs)
    print("지금 규칙이 한 번이라도 스스로 빠져나와 비교에서 빼는 자리", sorted(out)) if out else None
    rows = [line.split() for line in plan.read_text(encoding="utf-8").splitlines()]
    used.write_text("".join(" ".join([k, *(s for s in spots if s in keep)]) + "\n" for k, *spots in rows), encoding="utf-8")
    print("견줄 자리", sorted(keep))
    return 0 if keep else 1


def nine(root):
    rules = valid(root, "R")[0]
    keep, out = stuck_spots(rules)
    print("견줄 자리", sorted(keep), "비교에서 빼는 자리", sorted(out))
    got, tools = arms_of(root, NINE, None, dict.fromkeys(NINE, 3), keep)
    print(f"시험 판에서 쓴 돈 {paid(SMOKE):.3f}달러, 상한에 견줄 합 {paid(root) + paid(SMOKE):.3f}달러")
    for x in "EC":
        print("고른 것과 까닭:", NAME[x])
        story(valid(root, x)[0])
    scripts = {f.read_text(encoding="utf-8") for f in root.glob("[REC][1-3]*/spots_sha.txt")}
    if len(rules) != 3 or len(scripts) > 1:
        print("견주지 않음:", f"지금 규칙의 유효한 판이 {len(rules)}개다(3개라야 자리를 고른다)" if len(rules) != 3 else "판마다 spots.sh나 plan9.txt가 다르다")
        return 1
    return compare(got, tools, "EC", ("ER", "CR", "CE"), keep)


# ---- 다시 도는 6판(README 8절) ----
def asked(folder):
    """관제가 남긴 판단 기록(agent_log.jsonl)의 물음들."""
    f = folder / "agent_log.jsonl"
    return [r for r in map(json.loads, f.read_text(encoding="utf-8").splitlines()) if r["what"] == "decision"] if f.exists() else []


def doubts(run):
    """고장마다 모든 물음의 (고장, 보낸 자세가 그때의 참 자세에서 어긋난 cm, 도, 위치 의심). 참 자세는 truth.csv의 것이다. 값은 반올림하지 않는다."""
    true = {}
    with (run["folder"] / "truth.csv").open(encoding="utf-8") as f:
        for r in csv.DictReader(f):
            true.setdefault(r["robot"], []).append(tuple(float(r[k]) for k in ("t", "x", "y", "yaw")))
    out = []
    for f in run["pick"]["faults"]:
        for r in asked(run["folder"]):
            if r["robot"] == f.get("robot") and f["injected"] <= r["asked_at"] <= f["cleared"]:
                told, (_, x, y, yaw) = r["sent"]["pose"], min(true[r["robot"]], key=lambda p: abs(p[0] - r["asked_at"]))
                off = math.degrees(math.remainder(math.radians(told["yaw_deg"]) - yaw, math.tau))
                out.append((f["id"], 100 * math.dist((told["x"], told["y"]), (x, y)), off, r["sent"]["pose_doubt"]))
    return out


RIGHT_M, RIGHT_DEG = 2.0, 5.0  # 보낸 자세가 이 안이면 위치가 맞은 것으로 본다(9판에서 잰 오차 1.0 ~ 1.7 cm, 1도 안)


def ready(root):
    """본 판에 가도 되는가. 자리마다: 손 답이 넣은 만큼 모두 풀고(둘 이상) 그동안 새 접촉 0, 지금 규칙은 넣은 만큼 모두 못 풂(둘 이상), 위치가 맞은 물음에서 의심이 꺼짐.
    세지 않은 고장(효과 없음 · 짧게 끝남)이 하나라도 있으면 어긋남이다: 본 판에서도 그렇게 빠질 수 있다."""
    hands, rules, fine = valid(root, "H"), valid(root, "R"), True
    for r in hands[1] + rules[1]:
        print(r["name"], "무효:", "; ".join(r["bad"]))
    a, b = spots(rules[0]), spots(hands[0])
    for spot in ("F", "Z"):
        rule, hand = a.get(spot, []), b.get(spot, [])
        touched = [f["id"] for f in hand if f.get("held_contacts")]
        ok = len(rule) >= 2 and len(hand) >= 2 and all(f["outcome"] == "fail" for f in rule) and all(f["outcome"] == "solved" for f in hand) and not touched
        fine &= ok
        print(f"{spot}: 지금 규칙이 풂 {rate(rule)}, 손 답이 풂 {rate(hand)}, 그동안 새 접촉 {touched} -> {'맞음' if ok else '어긋남'} | {[f.get('why') or f['took_s'] for f in rule]} {[f.get('why') or f['took_s'] for f in hand]}")
    right_at = set()  # 위치가 맞은 물음이 있던 자리
    for r in rules[0] + hands[0]:
        print(r["name"], "세지 않음", r["others"], "| 적용된 값", " ".join((r["folder"] / "applied.txt").read_text(encoding="utf-8").split("\n")))
        fine &= not r["others"]
        for row in doubts(r) if r["arm"] == "hand" else ():  # 규칙 칸은 묻지 않는다
            right = row[1] <= RIGHT_M and abs(row[2]) <= RIGHT_DEG
            fine &= not (right and row[3])
            right_at |= {row[0].split("-")[0]} if right else set()
            print("   ", *row[:1], f"보낸 자세의 오차 {row[1]:.2f} cm {row[2]:.2f}도, 위치 의심 {row[3]}", "" if right else "(위치가 틀려 이 점검에 세지 않음)")
        limits = {v for v in re.findall(r"(?m)^agent_timeout_s: (\S+)", (r["folder"] / "fleet_params.yaml").read_text(encoding="utf-8"))}
        fine &= limits == {AI_VALUES["agent_timeout_s"]}
    if right_at != {"F", "Z"}:
        print("위치가 맞은 물음이 없는 자리가 있어 위치 의심을 확인하지 못했다:", sorted({"F", "Z"} - right_at))
        fine = False
    if len({r["same"] for r in rules[0] + hands[0]}) != 1:
        print("빌드나 도구가 다르다")
        fine = False
    print("점검", "통과" if fine else "어긋남")
    return 0 if fine else 1


REDO = {"R": "rule", "C": "choose"}


def redo(root):
    rules = valid(root, "R")[0]
    keep, out = stuck_spots(rules)
    print("견줄 자리", sorted(keep), "지금 규칙이 한 번이라도 스스로 빠져나와 판정에서 빼는 자리", sorted(out))
    want = dict.fromkeys(REDO, 3)
    print("---- 두 자리 모두(판정에 쓰지 않음)")
    arms_of(root, REDO, None, want)
    print("---- 견줄 자리만")
    got, tools = arms_of(root, REDO, None, want, keep, "RC")
    print("고른 것과 까닭:", NAME["C"])
    story(valid(root, "C")[0])
    scripts = {f.read_text(encoding="utf-8") for f in root.glob("[RC][1-3]*/spots_sha.txt")}
    if any(t["runs"] != 3 for t in got.values()) or len(scripts) > 1 or not keep:
        print("견주지 않음:", "견줄 자리가 없다" if not keep else "판마다 spots.sh나 plan9.txt가 다르다" if len(scripts) > 1 else "유효한 판이 칸마다 3개가 아니다")
        return 1
    return compare(got, tools, "C", ("CR",), keep)


def main():
    what, root = sys.argv[1], Path(sys.argv[2]).expanduser()
    if what == "--why":
        why = load(root)["bad"] if (root / "pick.json").exists() else ["no pick.json"]
        print("; ".join(why)) if why else None
    elif what == "--cap":
        sys.exit(cap(root, Path(sys.argv[3])))
    elif what == "--paid":
        print(f"{paid(root):.4f}")
    elif what == "--screen":
        screen(root)
    elif what == "--plan":
        rows, fine = [line.split() for line in Path(sys.argv[3]).read_text(encoding="utf-8").splitlines()], screen(root)
        out = sorted({s for _, *spots in rows for s in spots} - fine)
        print("확인을 통과하지 못해 비교에서 빼는 자리", out) if out else None
        Path(sys.argv[4]).write_text("".join(" ".join([k, *(s for s in spots if s in fine)]) + "\n" for k, *spots in rows), encoding="utf-8")
        sys.exit(not any(s in fine for _, *spots in rows for s in spots))
    elif what == "--left":
        sys.exit(left(root, Path(sys.argv[3]), Path(sys.argv[4])))
    elif what in ("--nine", "--check", "--redo"):
        sys.exit({"--nine": nine, "--check": ready, "--redo": redo}[what](root))
    else:
        sys.exit({"--four": four, "--three": three}[what](root, *(Path(a).expanduser() for a in sys.argv[3:])))


if __name__ == "__main__":
    main()
