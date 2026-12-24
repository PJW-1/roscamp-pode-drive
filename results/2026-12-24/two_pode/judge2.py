#!/usr/bin/env python3
"""두 대 장면의 셈(README.md 3절).
  judge2.py <판 폴더>            판 하나: two.json을 쓰고, 결과와 모델이 고른 차례를 찍는다
  judge2.py --why <판 폴더>      무효인 까닭 한 줄(유효하면 아무것도 안 찍음)
  judge2.py --table <판들의 뿌리>  R · C · Z 칸의 표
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

LETTERS = {"R": ("rule", "two"), "C": ("choose", "two"), "Z": ("choose", "one"), "H": ("hand", "two")}
RUNS = {"R": 3, "C": 6, "Z": 3}
NAME = {"R": "지금 규칙, 두 대", "C": "LLM, 두 대", "Z": "LLM, 뒤 로봇 없음", "H": "손 답(점검, 세지 않음)"}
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
    bad += [f"{k} is {values.get(k)}, not {v}" for k, v in j4.AI_VALUES.items() if arm == "choose" and values.get(k) != v]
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
    for t, robot, code, said in r["steps"]:
        print(f"   {t:6.1f} {robot} {code} {said[:260]}")


def load(folder):
    return json.loads((folder / "two.json").read_text(encoding="utf-8")) if (folder / "two.json").exists() else {"run": folder.name, "bad": ["not judged"]}


def table(root):
    tools = set()
    for x in "RCZ":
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
            print(f"   {r['run']} {r['outcome']} {r['why']} {r['took_s']} s, 틱이 가장 길게 멈춘 시간 {r.get('stalls', {}).get('longest_s', '-')} s")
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
    if sys.argv[1] == "--why":
        print("; ".join(load(Path(sys.argv[2]))["bad"]), end="")
        sys.exit()
    got = judge(Path(sys.argv[1]).resolve())
    (Path(sys.argv[1]) / "two.json").write_text(json.dumps(got, ensure_ascii=False, indent=1), encoding="utf-8")
    show(got)
