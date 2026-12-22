"""막힌 핑키를 에이전트가 풀었는지 판정한다. ROS 없이 돌고, 판이 남긴 파일만 읽는다(fleet_check.py와 같은 파일들).

    python3 agent_check.py --wait <fleet_record.jsonl> [--seconds 240]    판이 끝날 때까지 기다림
    python3 agent_check.py <결과 폴더>    판정하고 <폴더>/agent.json을 쓴다

막힘 · 풀림의 뜻과 기준은 README.md "막힌 핑키를 에이전트가 푸는 확인"과 같다.
"""

import argparse
import csv
import json
import math
import re
import sys
import time
from pathlib import Path

import arena_map
import fleet_check as fc

ROBOT = fc.ROBOT
# ---- 막힘 · 풀림: feat/agent-recovery의 results/2026-12-22/agent_gz/README.md 2.2절 ----
STOP_S, STOP_M, STOP_RAD = 1.0, 0.01, 0.05
NEAR_BOX = 0.45  # m, 상자 가운데에서 이 안에서 선 것만 막힘으로 센다(F2와 같음)
LEFT_START = 0.05  # m, 칸에서 나온 뒤의 멈춤만 센다
SOLVE_M, TOWARD_M, GOAL_M = 0.25, 0.10, 0.10
LIMIT_S = 120.0
RUN_LIMIT = 140.0  # s, 첫 이동부터 판을 끝내기까지
RULE_EVENTS = ("GOAL_RETRY", "REROUTE", "ZONE_MARKED_BLOCKED", "LOCAL_YIELD")


def events(lines) -> list[dict]:
    return [e for e in lines if e.get("out") == "EventOut" and e["robot"] == ROBOT]


def goals(lines) -> list[tuple]:
    """관제가 보낸 목적지 (시각, x, y). 에이전트가 고른 점(AGENT)은 목적지가 아니다."""
    out = []
    for e in lines:
        if e.get("out") in ("MoveOrderCmd", "MoveCmd") and e["robot"] == ROBOT and e.get("target_id") != "AGENT":
            end = e["base"][-1] if e["out"] == "MoveOrderCmd" else e
            out.append((e["t"], end["x"], end["y"]))
    return out


def stuck(truth, sent: float, scene: dict):
    """첫 이동 뒤, 칸에서 나와 상자 곁에서 처음 1 s 동안 선 때의 (시작 시각, 자리). 없으면 None."""
    rows = [r for r in truth if r[0] >= sent]
    centers = [((b[0] + b[2]) / 2, (b[1] + b[3]) / 2) for b in scene.values()]
    begin = 0
    for r in rows:
        while math.dist(rows[begin][1:3], r[1:3]) > STOP_M or abs(math.remainder(rows[begin][3] - r[3], math.tau)) > STOP_RAD:
            begin += 1
        at = rows[begin][1:3]
        if (r[0] - rows[begin][0] >= STOP_S and math.dist(at, rows[0][1:3]) >= LEFT_START
                and any(math.dist(at, c) <= NEAR_BOX for c in centers)):
            return rows[begin][0], at
    return None


def solved(truth, targets, since: float, at):
    """막힌 자리에서 0.25 m 넘게 벗어나며 그때 목적지에 0.10 m 넘게 가까워졌거나, 목적지에 0.10 m 안으로 닿은 시각."""
    for t, x, y, *_ in truth:
        target = next((g[1:] for g in reversed(targets) if g[0] <= t), None)
        if t < since or target is None:
            continue
        here, base = math.dist((x, y), target), math.dist(at, target)
        if (math.dist((x, y), at) >= SOLVE_M and here <= base - TOWARD_M) or (base > GOAL_M and here <= GOAL_M):
            return t
    return None


def tools(lines) -> list[dict]:
    """관제가 받아들여 실행한 에이전트의 도구 호출. 맞지 않아 쓰지 않은 기억(memory ... does not fit now)은 뺀다."""
    out = []
    for e in events(lines):
        m = re.match(r"(llm|fake|memory) (\w+) (\{.*\})$", e["detail"]) if e["code"] == "AGENT_ACT" else None
        if m:
            out.append(dict(t=e["t"], source=m[1], tool=m[2], args=m[3]))
    return out


def solver(lines, since: float, until: float) -> str:
    """막힌 때부터 풀린 때까지 마지막으로 로봇을 움직인 쪽: agent, rule, robot(스스로)."""
    who = before = "robot"  # before: 지금 시도 앞에 손댄 쪽
    held = False  # 에이전트가 맡고 있는가. 막히기 전부터 따라간다
    for e in events(lines):
        if e["t"] > until:
            break
        code = e["code"]
        if code == "AGENT_TRIGGER":
            held = True
        elif code in ("AGENT_SOLVED", "AGENT_RELEASED", "AGENT_HANDOFF"):
            held = False
        if e["t"] < since:
            continue
        if code == "AGENT_ACT" and tools([e]):
            who, before = "agent", before if who == "agent" else who
        elif code == "AGENT_RETRY" and who == "agent":  # 실행하지 못했거나 풀지 못한 시도
            who = before
        elif code in ("AGENT_RELEASED", "AGENT_HANDOFF"):
            who = {"AGENT_RELEASED": "robot", "AGENT_HANDOFF": "rule"}[code]
        elif code in RULE_EVENTS and not held:
            who = "rule"
    return who


def finish_time(lines):
    """작업대 앞(W_F)에 닿거나, 로봇이 격리되거나, 첫 이동부터 RUN_LIMIT이 지난 시각. 아직이면 None."""
    sent, last = None, set()
    for e in lines:
        if e.get("out") in ("MoveOrderCmd", "MoveCmd") and e["robot"] == ROBOT:
            sent = e["t"] if sent is None else sent
            if e["out"] == "MoveOrderCmd" and e["base"][-1]["end_node"] == "W_F":
                last.add(e["goal_id"])
        if e.get("in") == "on_move_result" and e["args"][0] == ROBOT and e["args"][1] in last and e["args"][2]:
            return e["t"]
        if e.get("code") == "ROBOT_ISOLATED" and e["robot"] == ROBOT:
            return e["t"]
        if sent is not None and e.get("t", 0.0) > sent + RUN_LIMIT:
            return e["t"]
    return None


def judge(lines, truth, real_time: float, shape, boxes: dict, scene: dict, topics, exits, end_wall) -> dict:
    """truth는 (t, x, y, yaw) 줄들, scene은 막는 상자들. 닿음은 판 시작부터 판이 끝난 때까지 본다."""
    moves, ended = goals(lines), finish_time(lines)
    out = {"real_time_factor": real_time, "tools": tools(lines), "stuck_s": None, "solved_by": None, "solved_tool": None,
           "events": [dict(t=e["t"], code=e["code"], detail=e["detail"]) for e in events(lines)
                      if e["code"].startswith("AGENT_") or e["code"] in (*RULE_EVENTS, "GOAL_FAILED", "ROBOT_ISOLATED")]}
    if moves and truth:
        sent, end = moves[0][0], ended or truth[-1][0]
        rows = [r for r in truth if r[0] <= end]
        near = [(fc.gap(fc.body(shape, r[1:4]), [(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]), name, r[0])
                for r in rows for name, b in {**boxes, **scene}.items()
                if b[0] - 0.3 < r[1] < b[2] + 0.3 and b[1] - 0.3 < r[2] < b[3] + 0.3]
        out["min_gap_m"], out["min_gap_to"], out["min_gap_t"] = min(near, default=(math.inf, "", 0.0))
        out["min_box_gap_m"] = min((g for g, name, _ in near if name in scene), default=math.inf)
        for a in out["tools"]:  # 도구가 로봇까지 갔는가: 관제가 원래 길을 다시 보내기 전까지 움직인 거리
            back = min((g[0] for g in moves if g[0] > a["t"]), default=end)
            on_way = [q for q in rows if a["t"] <= q[0] <= back]
            a["moved_m"] = max((math.dist(on_way[0][1:3], q[1:3]) for q in on_way), default=0.0)
        times = [sent, *(r[0] for r in rows if r[0] >= sent), end]
        out["truth_hole_s"] = max(b - a for a, b in zip(times, times[1:], strict=False))
        seen = [sent, *(s["t"] for s in topics if sent <= s["t"] <= end), end]
        out["watch_hole_s"] = max(b - a for a, b in zip(seen, seen[1:], strict=False))
        out["other_publishers"] = next(({"t": s["t"], **s["topics"]} for s in topics
                                        if sent <= s["t"] <= end and s["topics"] != fc.PUBLISHERS), None)
        found = stuck(rows, sent, scene)
        if found:
            out["stuck_s"], out["stuck_at"] = found
            t = solved(rows, moves, *found)
            if t is not None:
                out["solve_s"], out["solved_by"] = t - found[0], solver(lines, found[0], t)
                if out["solved_by"] == "agent":
                    out["solved_tool"] = [a["tool"] for a in out["tools"] if found[0] <= a["t"] <= t][-1]
    if end_wall is not None:
        out["died_during"] = fc.exits_before(exits, end_wall)
    in_time = out.get("solve_s", math.inf) <= LIMIT_S
    out["checks"] = {
        "the end is recorded": ended is not None,
        "stuck": out["stuck_s"] is not None,
        "agent tool accepted": bool(out["tools"]),
        "solved in 120 s": in_time,
        "agent solved": in_time and out["solved_by"] == "agent",
        "no contact": out.get("min_gap_m", 0.0) > fc.MIN_GAP,
        "real time": real_time >= fc.REAL_TIME,
        "truth is whole": out.get("truth_hole_s", math.inf) <= fc.TRUTH_HOLE,
        "only our publishers": out.get("watch_hole_s", math.inf) <= fc.WATCH_HOLE and out["other_publishers"] is None,
        "no node died": any(e["name"].startswith("wait_ready") for e in exits) and out.get("died_during") == [],
    }
    out["verdict"] = "PASS" if all(out["checks"].values()) else "FAIL"
    # 가짜 모델이 한 번이라도 섞인 판은 도구 확인일 뿐이다
    out["counts_as_agent_result"] = bool(out["tools"]) and all(a["source"] != "fake" for a in out["tools"])
    return out


def wait(record: Path, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end and finish_time(fc.read_lines(record)) is None:
        time.sleep(0.5)
    (record.parent / "move_end").write_text(repr(time.time()))


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path, nargs="?")
    p.add_argument("--wait", type=Path)
    p.add_argument("--seconds", type=float, default=240.0)
    a = p.parse_args()
    if a.wait:
        wait(a.wait, a.seconds)
        return 0
    bridge, mark, truth = a.folder / "bridge.json", a.folder / "move_end", []
    made = json.loads(bridge.read_text(encoding="utf-8")) if bridge.exists() else {}
    if (a.folder / "truth.csv").exists():
        with (a.folder / "truth.csv").open(newline="") as f:
            truth = [tuple(float(r[k]) for k in ("t", "x", "y", "yaw")) for r in csv.DictReader(f)]
    result = judge(fc.read_lines(a.folder / "fleet_record.jsonl"), truth, made.get("real_time_factor", 0.0),
                   fc.footprint(), arena_map.boxes(fc.LAYOUT), made.get("boxes", {}),
                   fc.read_lines(a.folder / "topics.jsonl"), fc.read_lines(a.folder / "exits.jsonl"),
                   float(mark.read_text()) if mark.exists() else None)
    (a.folder / "agent.json").write_text(json.dumps(result, indent=1, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(result, indent=1, ensure_ascii=False))
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
