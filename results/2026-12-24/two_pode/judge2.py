#!/usr/bin/env python3
"""두 대 장면의 셈(README.md 3절).
  judge2.py <판 폴더>            판 하나: two.json을 쓰고, 결과와 모델이 고른 차례를 찍는다
  judge2.py --why <판 폴더>      무효인 까닭 한 줄(유효하면 아무것도 안 찍음)
  judge2.py --table <판들의 뿌리>  R · C · Z · P 칸의 표
  judge2.py --rows <판들의 뿌리>   LLM 판마다 물음 수 · 기다린 시간 · 뒤 로봇이 옮긴 거리 · 앞 로봇이 나간 길(README 10절의 표)
접촉은 다시 투입한 때부터 판 끝까지 참 자세의 몸 다각형으로 잰다(agent_gz/fault_judge.py와 같은 셈)."""
import json
import math
import re
import statistics
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
RES = HERE.parents[1]
sys.path[:0] = [str(HERE), str(RES / "2026-12-23/tight_spots"), str(RES / "2026-12-22/agent_pick"), str(RES / "2026-12-22/agent_gz")]
import fault_judge as fj  # noqa: E402
import judge4 as j4  # noqa: E402
from pick_judge import RTF_MIN, events_of, widest_gap  # noqa: E402

LETTERS = {"R": ("rule", "two"), "C": ("choose", "two"), "Z": ("choose", "one"), "H": ("hand", "two"), "P": ("choose", "pair"), "J": ("hand", "pair"), "F": ("choose", "pair"), "N": ("choose", "north"), "S": ("choose", "south")}
RUNS = {"R": 3, "C": 6, "Z": 3, "P": 6, "F": 6, "N": 6, "S": 6}
NAME = {"R": "지금 규칙, 두 대", "C": "LLM, 두 대", "Z": "LLM, 뒤 로봇 없음", "H": "손 답(점검, 세지 않음)", "P": "LLM, 두 로봇을 함께", "J": "손 답, 두 로봇을 함께(점검, 세지 않음)", "F": "LLM, 두 로봇을 함께, 상황을 숫자로 알려 줌", "N": "F와 같고 뒤 북쪽에 상자를 더함", "S": "F와 같고 뒤 남쪽에 상자를 더함"}
PAIRS, TOLD_FACTS = ("pair", "north", "south"), "FNS"  # 두 로봇을 함께 움직이는 장면 · agent_facts를 켠 칸
PAIR_WAITS = {"agent_timeout_s": "25.0", "agent_more_s": "15.0"}  # 두 로봇 장면만의 시한(README 9.1절)
BACK_M, RIGHT_M, MOVING_MS = 0.05, 0.03, 0.01  # README 8.2절: 후진 · 오른쪽으로 센 거리(m)와 움직인 것으로 보는 속도(m/s)
SHELF_X, SHELF_Y, SOUTH_X0 = (0.654, 1.574), (0.404, 0.754), 0.704  # 가운데 통로: 북쪽 진열대의 양 끝과 두 진열대 앞면, 남쪽 진열대의 서쪽 끝(지도 v7, m)
START_M, START_DEG = 0.01, 2.0  # 장면이 열릴 때 참 자리가 정한 자리에서 이만큼 안이어야 한다
TOLD = ("AGENT_TRIGGER", "AGENT_DECISION", "AGENT_REFUSED", "AGENT_ACT", "AGENT_MAKE_WAY", "AGENT_RETRY", "AGENT_SOLVED", "AGENT_HANDOFF", "AGENT_RELEASED", "GOAL_RETRY", "GOAL_FAILED", "ROBOT_ISOLATED")
SHOWN = re.compile(r"^(\S+) kind \w layout \d arm (\w+) .*?built (\S+) script (\S+) scene (\w+) (\S+) start")


def judge(folder):
    recs = {}
    for r in map(json.loads, (folder / "faults.jsonl").read_text(encoding="utf-8").splitlines()):
        recs.setdefault(r["what"], r)
    m = SHOWN.search((folder / "meta.txt").read_text(encoding="utf-8"))
    data = yaml.safe_load((folder / "scene.yaml").read_text(encoding="utf-8"))
    arm, robots = m[2], list(data["robots"])
    inj, end = recs.get("injected"), recs.get("cleared")
    out = {"run": folder.name, "arm": arm, "scene": m[5], "same": [m[3], m[4], m[6]], "bad": []}
    bad = out["bad"]
    want = LETTERS.get(folder.name[0])
    if want and want != (arm, m[5]):
        bad.append(f"{folder.name} ran arm {arm} in scene {m[5]}")
    if not inj or not end:
        bad.append("the scene did not open" if not inj else "the run was cut")
        return out
    tracks, objects = fj.tracks_of(folder), fj.objects_of(folder)
    events, t0, t1 = events_of(folder), inj["t"], end["t"]
    away = [r for r in ("pode1", "pode2", "pode3") if r not in robots]
    bad += [b for b in [*fj.live_check(folder), *(j4.unrecorded(folder) if arm == "rule" else [])] if not any(f"live {r} " in b for r in away)]
    bad += j4.filtered(folder) + fj.truth_check(folder, [{"id": "S-1", "injected": t0, "cleared": t1}], robots)
    values = dict(re.findall(r"(?m)^(\w+): (\S+)", (folder / "fleet_params.yaml").read_text(encoding="utf-8")))
    got = tuple(values.get(k) for k in j4.SWITCH_KEYS)
    bad += [f"arm {arm} ran with {dict(zip(j4.SWITCH_KEYS, got, strict=True))}"] if got != j4.SWITCHES[arm] else []
    pair = "true" if m[5] in PAIRS and arm != "rule" else "false"  # 앞 묶음의 yaml에는 이 값이 없다(끔)
    bad += [f"agent_pair is {values.get('agent_pair')}, not {pair}"] if values.get("agent_pair", "false") != pair else []
    told = "true" if folder.name[0] in TOLD_FACTS else "false"
    bad += [f"agent_facts is {values.get('agent_facts')}, not {told}"] if values.get("agent_facts", "false") != told else []
    out["model"] = values.get("agent_model") if arm == "choose" else ""
    # 12-28 전의 yaml에는 agent_more_s가 없다: 그때는 이 장면도 12초였다
    waits = PAIR_WAITS if m[5] in PAIRS and "agent_more_s" in values else {"agent_more_s": "0"} if "agent_more_s" in values else {}
    bad += [f"{k} is {values.get(k)}, not {v}" for k, v in {**j4.AI_VALUES, **waits}.items() if arm == "choose" and values.get(k) != v]
    # start 기록은 시뮬 시계가 들어오기 전이라 시각이 0일 수 있다(거기서부터 재면 비가 실제보다 높다). 상자를 놓은 때부터 잰다
    first, last = recs["boxes"], recs["schedule_done"] if "schedule_done" in recs else end
    out["rtf"] = round((last["t"] - first["t"]) / max(last["wall"] - first["wall"], 1e-6), 3)
    bad += [f"rtf {out['rtf']}"] if out["rtf"] < RTF_MIN else []
    out["truth_gap_s"] = round(widest_gap(tracks), 3)
    for r in robots:
        (x, y, deg), at = data["robots"][r]["start"], inj["at"][r]
        off, turned = math.dist((x, y), at[:2]), abs(math.degrees(math.remainder(at[2] - math.radians(deg), math.tau)))
        bad += [f"{r} started {off * 100:.1f} cm, {turned:.1f} deg off"] if off > START_M or turned > START_DEG else []
    for e in events:
        # 거절당한 뒤 탈출 RL을 바로 쓰면 넘김이 남지 않는다: 그 결정 글에서 찾는다(judge4.py와 같다)
        if (e["code"] == "AGENT_HANDOFF" and j4.REFUSED.match(e["detail"])) or (
                e["code"] == "AGENT_DECISION" and e["detail"].startswith("rule rl_escape") and j4.REFUSED.search(e["detail"])):
            bad.append(f"API refused: {e['detail'][:160]}")
            break
    done = recs.get("solved") or recs.get("fail")
    out.update(outcome=end["outcome"], why=end["why"], took_s=done["took_s"], contacts=fj.contacts(tracks, objects, {}, t0, t1),
               isolated=sorted({e["source"] for e in events if e["code"] == "ROBOT_ISOLATED" and t0 <= float(e["t"]) <= t1}),
               usage=fj.usage_at(events, math.inf),
               ends={r: [round(v, 3) for v in tracks[r][-1][1:]] for r in robots})
    out["steps"] = [[round(float(e["t"]) - t0, 1), e["source"], e["code"], e["detail"]] for e in events
                    if e["source"] in robots and e["code"] in TOLD and t0 - 1.0 <= float(e["t"]) <= t1]
    out["stalls"] = stalls(folder, t0, t1)
    out["asked"] = [{k: r.get(k) for k in ("asked_at", "attempt", "source", "tools", "action", "note", "handoff")} for r in j4.asked(folder)]
    # 뒤 로봇이 비켜 선 자리(참 자리): 처음 자리에서 가장 멀리 간 때가 아니라 막힌 로봇의 일이 끝난 때의 자리다
    solved = t0 + done["took_s"]
    out["at_the_end_of_it"] = {r: [round(v, 3) for v in min(tracks[r], key=lambda p: abs(p[0] - solved))[1:]] for r in robots}
    if len(robots) == 2:
        other = next(r for r in robots if r != data["scene"]["stuck"])
        out["aside"] = aside(tracks, data["scene"]["stuck"], other, t0, solved, out["steps"])
    return out


def aside(tracks, stuck, other, t0, t1, told):
    """다른 로봇이 어떻게 비켰나(README 8.2절), 참 자세로: 뒤로 간 거리 · 오른쪽으로 옮긴 거리(처음 방향에서) · 두 로봇이 함께 움직인 시간 · 막힌 로봇이 떠날 때 먼저 움직이고 있었나."""
    def speeds(r):
        """[(시각, 앞으로 가는 속도 m/s, 빠르기 m/s)], 0.5초 간격으로."""
        got, last = [], None
        for t, x, y, yaw in tracks[r]:
            if not t0 <= t <= t1:
                continue
            if last is None:
                last = (t, x, y, yaw)
            elif t - last[0] >= 0.5:
                dt, dx, dy, mid = t - last[0], x - last[1], y - last[2], last[3] + math.remainder(yaw - last[3], math.tau) / 2
                got.append((t, (dx * math.cos(mid) + dy * math.sin(mid)) / dt, math.hypot(dx, dy) / dt, dt))
                last = (t, x, y, yaw)
        return got
    a, b = speeds(stuck), speeds(other)
    inside = [p for p in tracks[other] if t0 <= p[0] <= t1]
    (x0, y0, yaw0), (x1, y1, _) = inside[0][1:], inside[-1][1:]
    going = {round(t * 2) for t, _, v, _ in b if v > MOVING_MS}
    out = {"other": other, "back_m": round(sum(-v * dt for _, v, s, dt in b if v < 0 and s > MOVING_MS), 3),
           "right_m": round((x1 - x0) * math.sin(yaw0) - (y1 - y0) * math.cos(yaw0), 3),
           "together_s": round(sum(dt for t, _, v, dt in a if v > MOVING_MS and {round(t * 2) - 1, round(t * 2), round(t * 2) + 1} & going), 1),
           "first_move_s": {r: next((round(t - t0, 1) for t, _, v, _ in got if v > MOVING_MS), None) for r, got in ((stuck, a), (other, b))}}
    ordered = [said for _, _, code, said in told if code == "AGENT_ACT" and " make_way " in said and "'to': 'steps'" in said and other in said]
    out["ordered_back"] = any("back" in re.search(r"'steps': '([^']*)'", s)[1] for s in ordered)
    out["backed_aside"] = out["ordered_back"] and out["back_m"] >= BACK_M
    out["to_the_right"] = out["right_m"] >= RIGHT_M
    return out


def stalls(folder, t0, t1):
    """장면이 열린 뒤 관제의 틱이 가장 길게 멈춘 시간과, 물음마다 [물은 때, 상태를 계산한 시간](README 7.2절). 물음이 없으면 빈 목록."""
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as lines:
        ticks = [r["t"] for r in map(json.loads, lines) if r.get("in") == "tick" and t0 <= r["t"] <= t1]
    log = folder / "agent_log.jsonl"
    asked = [r for r in map(json.loads, log.read_text(encoding="utf-8").splitlines()) if r["what"] == "decision"] if log.exists() else []
    return {"longest_s": round(max((b - a for a, b in zip(ticks, ticks[1:], strict=False)), default=math.inf), 2),
            "looked": [[round(r["asked_at"] - t0, 1), r.get("looked_s")] for r in asked]}


def show(r):
    print(f"== {r['run']} {r['arm']} {r['scene']} {'유효' if not r['bad'] else '무효: ' + '; '.join(r['bad'])}")
    if "outcome" not in r:
        return
    print(f"   {r['outcome']} {r['why']} {r['took_s']} s, 접촉 {r['contacts'] or '없음'}, 격리 {r['isolated'] or '없음'}, 실시간 비 {r['rtf']}, 요청 {r['usage'].get('calls', 0):.0f}번 {r['usage'].get('cost_usd', 0):.3f}달러, 끝난 때의 자리 {r['at_the_end_of_it']}")
    print(f"   관제 틱이 가장 길게 멈춘 시간 {r['stalls']['longest_s']} s, 물음마다 [물은 때, 상태 계산] {r['stalls']['looked']}")
    print(f"   모델 {r.get('model') or '-'}{', 뒤 로봇 ' + asided(r) if 'aside' in r else ''}")
    for t, robot, code, said in r["steps"]:
        print(f"   {t:6.1f} {robot} {code} {said[:260]}")


def asided(r):
    a = r["aside"]
    return (f"후진으로 비킴 {'예' if a['backed_aside'] else '아니오'}(뒤로 {a['back_m'] * 100:.0f} cm, 오른쪽으로 {a['right_m'] * 100:.0f} cm), "
            f"두 로봇이 함께 움직인 시간 {a['together_s']} s, 처음 움직인 때 {a['first_move_s']}")


def row(folder):
    """README 10절의 표 한 줄: 움직임은 모두 참 자세로, 다시 투입한 때부터 앞 로봇이 진열대 사이를 벗어난 때(못 풀면 판정이 난 때)까지."""
    r, recs = load(folder), {}
    if r["bad"] or "aside" not in r:
        return f"{r['run']} 무효: {'; '.join(r['bad'])}"
    for x in map(json.loads, (folder / "faults.jsonl").read_text(encoding="utf-8").splitlines()):
        recs.setdefault(x["what"], x)
    t0, t1 = recs["injected"]["t"], recs["injected"]["t"] + r["took_s"]
    tracks, stuck = fj.tracks_of(folder), yaml.safe_load((folder / "scene.yaml").read_text(encoding="utf-8"))["scene"]["stuck"]
    b = [p for p in tracks[r["aside"]["other"]] if t0 <= p[0] <= t1]
    yaw = b[0][3]
    side = [(p[1] - b[0][1]) * math.sin(yaw) - (p[2] - b[0][2]) * math.cos(yaw) for p in b]  # 처음 방향의 오른쪽이 +
    back, last = 0.0, b[0]
    for p in b[1:]:
        if p[0] - last[0] >= 0.5:
            mid = last[3] + math.remainder(p[3] - last[3], math.tau) / 2
            gone = (p[1] - last[1]) * math.cos(mid) + (p[2] - last[2]) * math.sin(mid)
            back, last = back + (-gone if gone < -0.001 else 0.0), p
    a = [p for p in tracks[stuck] if t0 <= p[0] <= t1]
    off = next((p for p in a if not (SHELF_X[0] < p[1] < SHELF_X[1] and SHELF_Y[0] < p[2] < SHELF_Y[1])), None)
    way = "못 나감" if off is None else ("서쪽 끝" if off[1] <= SHELF_X[0] or off[2] <= SHELF_Y[0] and off[1] < SOUTH_X0 else "동쪽 끝" if off[1] >= SHELF_X[1] else "남쪽 진열대 사이") + f"(x {off[1] * 100:.0f}, y {off[2] * 100:.0f})"
    asked = [x for x in map(json.loads, (folder / "agent_log.jsonl").read_text(encoding="utf-8").splitlines()) if x["what"] == "decision"
             and x.get("source") in ("llm", "") and x["robot"] == stuck and t0 <= x["asked_at"] <= t1]  # 시한을 넘긴 물음은 source가 빈 글이다
    return (f"{r['run']} {r['outcome']} {r['why']} 접촉 {r['contacts'] or '없음'} | 물음 {len(asked)} {[round(x['latency_s'], 1) for x in asked]}{' (시한 넘김 ' + str(sum(x['source'] == '' for x in asked)) + ')' if any(x['source'] == '' for x in asked) else ''} 합 {sum(x['latency_s'] for x in asked):.1f} s | 푼 시간 {r['took_s']} s | "
            f"뒤로 {back * 100:.0f} · 왼쪽 {max(0.0, -min(side)) * 100:.0f} · 오른쪽 {max(0.0, max(side)) * 100:.0f} cm(끝 자리 x {b[-1][1] * 100:.0f}, y {b[-1][2] * 100:.0f}) | 함께 {r['aside']['together_s']} s | "
            f"나간 길 {way}, 끝 x {a[-1][1] * 100:.0f} y {a[-1][2] * 100:.0f} | {r['usage'].get('cost_usd', 0):.3f}달러 | 실시간 비 {r['rtf']}")


def load(folder):
    return json.loads((folder / "two.json").read_text(encoding="utf-8")) if (folder / "two.json").exists() else {"run": folder.name, "bad": ["not judged"]}


def table(root):
    tools = set()
    for x in [x for x in RUNS if any(root.glob(f"{x}[1-9]*/meta.txt"))]:
        runs = [load(p.parent) for p in sorted(root.glob(f"{x}[1-9]*/meta.txt"))]
        for r in (r for r in runs if r["bad"]):
            print(f"{r['run']} 무효: {'; '.join(r['bad'])}")
        good = {}
        for r in (r for r in runs if not r["bad"]):
            good.setdefault(r["run"][:2], r)  # 같은 번호에서는 처음 유효한 것 하나만 센다
        rows, took = list(good.values()), [r["took_s"] for r in good.values() if r["outcome"] == "solved"]
        tools |= {tuple(r["same"]) for r in rows}
        print(f"{NAME[x]}: 유효한 판 {len(rows)}/{RUNS[x]}, 푼 판 {len(took)}, 접촉이 난 판 {sum(bool(r['contacts']) for r in rows)} {[(r['run'], r['contacts']) for r in rows if r['contacts']]}, "
              f"격리된 판 {sum(bool(r['isolated']) for r in rows)}, 푼 시간 가운데값 {statistics.median(took) if took else '-'} s, 요청 {sum(r['usage'].get('calls', 0) for r in rows):.0f}번")
        for r in rows:
            print(f"   {r['run']} {r['outcome']} {r['why']} {r['took_s']} s, 접촉 {r['contacts'] or '없음'}, 틱이 가장 길게 멈춘 시간 {r.get('stalls', {}).get('longest_s', '-')} s, 모델 {r.get('model') or '-'}{', ' + asided(r) if 'aside' in r else ''}")
            for t, robot, code, said in r["steps"]:
                if code in ("AGENT_ACT", "AGENT_REFUSED", "AGENT_RETRY", "AGENT_HANDOFF"):
                    print(f"      {t:6.1f} {robot} {code[6:]} {said[:200]}")
    print(f"쓴 돈 {j4.paid(root):.3f}달러(무효인 판도 든다)")
    if len(tools) > 1:
        print("빌드나 도구가 다르다", sorted(tools))
    return 0 if len(tools) == 1 else 1


if __name__ == "__main__":
    if sys.argv[1] == "--table":
        sys.exit(table(Path(sys.argv[2]).expanduser()))
    if sys.argv[1] == "--rows":
        print("\n".join(row(p.parent) for p in sorted(Path(sys.argv[2]).expanduser().glob("[CPFNS][1-9]*/two.json"))))
        sys.exit()
    if sys.argv[1] == "--why":
        print("; ".join(load(Path(sys.argv[2]))["bad"]), end="")
        sys.exit()
    got = judge(Path(sys.argv[1]).resolve())
    (Path(sys.argv[1]) / "two.json").write_text(json.dumps(got, ensure_ascii=False, indent=1), encoding="utf-8")
    show(got)
