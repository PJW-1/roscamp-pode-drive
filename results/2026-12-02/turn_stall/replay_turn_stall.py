#!/usr/bin/env python3
"""실물 bag의 자세 · odom을 pode_fsm nav_goal 정체 감시에 다시 넣어 LOCAL_YIELD · BLOCKED를 센다(ROS 없음).

입력: extract_replay_inputs.py가 만든 *.json.gz. 다리마다 새 PodeFsm에 nav_goal을 보내고 20 Hz로 tick한다.
앞 물체 없음, 상대 로봇 없음(후진 없음)으로 둔다. nav2_direct 다리(pode_fsm 없이 돈 판)는 "감시가 있었다면"이다.

사용:
  PYTHONPATH=<pode_fsm 소스 폴더> python3 replay_turn_stall.py <입력 폴더> <판 이름> [key=value ...] > out.json
  예: nav_turn_one_way=false. 값 없는 판 이름은 FsmParams 기본값.
"""
from __future__ import annotations

import bisect
import gzip
import json
import sys
import time
from pathlib import Path

from pode_fsm.core import BLOCKED, RECOVERING, FsmParams, PodeFsm
from pode_fsm.nav_goal import MODE_NAV_GOAL

STEP_S = 0.05  # pode_fsm control_rate_hz 20
MODES = ("nav_goal", "nav2_direct")


def no_obstacle(_points):
    return False


def parse(kv: list[str]) -> dict:
    out = {}
    for item in kv:
        k, v = item.split("=", 1)
        out[k] = {"true": True, "false": False}.get(v.lower(), None)
        if out[k] is None:
            out[k] = float(v)
    return out


# ---- 다리 시각을 로봇 시계로 맞춤: state의 current_goal이 바뀐 때 ----
def robot_span(leg: dict, state: list) -> tuple[float, float, str]:
    if leg["mode"] != "nav_goal":
        return leg["t_start"], leg["t_end"], "legs"
    start = next((r[0] for r in state
                  if r[3] == leg["target_id"] and leg["t_start"] - 1.5 <= r[0] <= leg["t_end"]), None)
    if start is None:
        return leg["t_start"], leg["t_end"], "legs"
    end = next((r[0] for r in state if r[0] > start and r[3] != leg["target_id"]), leg["t_end"])
    return start, end, "state"


def recorded(state: list, t0: float, t1: float) -> list:
    ev, prev = [], None
    for t, s, ly, _goal in state:
        if t0 <= t <= t1 + 0.2:
            key = "LOCAL_YIELD" if s == RECOVERING and ly == "wait" else "BLOCKED" if s == BLOCKED else None
            if key and key != prev:
                ev.append([round(t, 2), key])
            prev = key
    return ev


def replay_leg(params: dict, robot: str, leg: dict, t0: float, t1: float, pose, speed) -> tuple:
    ts = [p[0] for p in pose]
    i = bisect.bisect_left(ts, t0)
    if i >= len(pose):
        return [], 0, 0.0
    st = [s[0] for s in speed]

    def speed_at(t):
        k = bisect.bisect_right(st, t) - 1
        return (speed[k][1], speed[k][2]) if k >= 0 else (0.0, 0.0)

    fsm = PodeFsm(FsmParams(**params), robot_id=robot)
    first = pose[i]
    fsm.heartbeat(first[0])
    fsm.tick(first[0] - STEP_S, first[1:4], speed_at(first[0]), no_obstacle)
    fsm.move("leg", first[0], leg["target_id"], tuple(leg["target"]), [], first[1:4], mode=MODE_NAV_GOAL)
    ev, prev, n, spent = [], None, 0, 0.0
    for t, x, y, yaw in pose[i:]:
        if t > t1:
            break
        fsm.heartbeat(t)
        c = time.perf_counter()
        fsm.tick(t, (x, y, yaw), speed_at(t), no_obstacle)
        spent += time.perf_counter() - c
        n += 1
        s = fsm.state()
        key = ("LOCAL_YIELD" if s == RECOVERING and fsm.local_yield_step() == "wait"
               else "BLOCKED" if s == BLOCKED else None)
        if key and key != prev:
            ev.append([round(t, 2), key])
        prev = key
    return ev, n, spent


def main() -> int:
    folder, label, params = Path(sys.argv[1]), sys.argv[2], parse(sys.argv[3:])
    out = {"label": label, "params": params, "runs": []}
    ticks, spent = 0, 0.0
    for f in sorted(folder.glob("*.json.gz")):
        d = json.load(gzip.open(f))
        if not d["pose"]:
            continue
        run = {"file": f.name, "run": d["run"], "robot": d["robot"], "legs": []}
        for k, leg in enumerate(d["legs"]):
            if leg["mode"] not in MODES or leg.get("target") is None:
                continue
            t0, t1, how = robot_span(leg, d["state"])
            ev, n, sp = replay_leg(params, d["robot"], leg, t0, t1, d["pose"], d["speed"])
            ticks, spent = ticks + n, spent + sp
            run["legs"].append({"k": k, "target_id": leg["target_id"], "mode": leg["mode"],
                                "t0": round(t0, 2), "t1": round(t1, 2), "span": how, "ticks": n,
                                "replay": ev,
                                "recorded": recorded(d["state"], t0, t1) if leg["mode"] == "nav_goal" else None})
        out["runs"].append(run)
    out["tick_us"] = round(1e6 * spent / max(ticks, 1), 2)
    out["ticks"] = ticks
    json.dump(out, sys.stdout, ensure_ascii=False, indent=1)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
