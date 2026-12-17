#!/usr/bin/env python3
"""실물 bag의 비용 지도 위에서 NavFn과 Smac 2D(비용 벌점 2 · 4 · 8) 길을 같은 시작 · 목표로 짜고 길과 지도를 남긴다.

results/2026-12-16/plan_fail_retry/cause/replay_planner.py를 그대로 불러 쓴다. planner_server 하나에 계획기를
모두 올려 같은 비용 지도를 본다. 길 · 지도는 <결과 폴더>/paths.npz, 셈은 judge.py가 한다.
사용: ROS_DOMAIN_ID=<빈 도메인> replay_paths.py <로봇> <bag> <launch 로그> <nav2_params.yaml> <지도 yaml> <keepout yaml> <결과 폴더>
"""
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
sys.path.insert(0, str(REPO / "results/2026-12-16/plan_fail_retry/cause"))
sys.path.insert(0, str(REPO / "tools/real_pode"))
robot = sys.argv.pop(1)
import replay_planner as rp  # noqa: E402
from make_params import SMAC2D, SMAC2D_PLUGIN  # noqa: E402

# 이름: cost_travel_multiplier(None이면 NavFn). NavFn은 칸 비용을 (50 + 0.8 c) / 50으로 세므로 벌점 4.03과 같다
PLANNERS = {"GridBased": None, "smac2": 2.0, "smac4": 4.0, "smac8": 8.0}

rp.ROBOT = robot
rp.VARIANTS = ("base",)
_params_for = rp.params_for


def params_for(variant, nav2, keepout):
    out = _params_for(variant, nav2, keepout)
    p = out[f"/replay/{variant}/planner_server"]["ros__parameters"]
    navfn = p["GridBased"]
    for name, k in PLANNERS.items():
        if k is not None:
            p[name] = {"plugin": SMAC2D_PLUGIN, **SMAC2D, "cost_travel_multiplier": k,
                       "tolerance": navfn["tolerance"], "allow_unknown": navfn["allow_unknown"]}
    p["planner_plugins"] = list(PLANNERS)
    return out


def plan(node, planner, start, goal):
    """(오류 코드, 길 N×2, 계획 ms). 오류 0이면 길이 있다."""
    g = rp.ComputePathToPose.Goal(goal=node._at(goal), start=node._at(start), planner_id=planner, use_start=True)
    handle = rp.wait(node.ask["base"].send_goal_async(g))
    res = rp.wait(handle.get_result_async()) if handle is not None and handle.accepted else None
    if res is None:
        return -1, None, 0.0
    r = res.result
    xy = np.array([(p.pose.position.x, p.pose.position.y) for p in r.path.poses], dtype=np.float32)
    code = 0 if res.status == 4 and len(xy) else (r.error_code or -2)
    return code, (xy if code == 0 else None), r.planning_time.sec * 1e3 + r.planning_time.nanosec * 1e-6


def ask_all(node, events, out):
    rows, keep, names = [], {}, list(PLANNERS)
    for k, (t, kind, goal) in enumerate(events):
        while node.now_s() < t:
            time.sleep(0.005)
        pose = node.pose()
        if pose is None or "base" not in node.grid:
            print(f"{t:.2f}: no pose or costmap, skipped", flush=True)
            continue
        row = dict(i=k, kind=kind, t=f"{t:.2f}", late_s=f"{node.now_s() - t:.2f}", x=f"{pose[0]:.3f}", y=f"{pose[1]:.3f}",
                   goal_x=f"{goal[0]:.3f}", goal_y=f"{goal[1]:.3f}")
        for name in names[k % len(names):] + names[:k % len(names)]:  # 먼저 묻는 계획기를 돌려 가며 바꾼다
            end = time.monotonic() + rp.ASK_S
            while True:
                code, xy, ms = plan(node, name, pose[:2], goal)
                if code != 207 or time.monotonic() > end:
                    break
            row[f"code_{name}"], row[f"ms_{name}"] = code, f"{ms:.1f}"
            if xy is not None:
                keep[f"{k}_{name}"] = xy
        m = node.grid["base"]
        keep[f"{k}_grid"] = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        keep["geometry"] = np.array([m.info.resolution, m.info.origin.position.x, m.info.origin.position.y])
        if kind == "fail":  # 실물 트리처럼 실패 뒤 전역 코스트맵을 비운다
            node.clear["base"].call_async(rp.ClearEntireCostmap.Request())
        order = ["i", "kind", "t", "late_s", "x", "y", "goal_x", "goal_y"] + [f"{a}_{n}" for n in names for a in ("code", "ms")]
        rows.append({c: row[c] for c in order})
        print(rows[-1], flush=True)
    np.savez_compressed(os.path.join(out, "paths.npz"), **keep)
    return rows


rp.params_for, rp.ask_all = params_for, ask_all
if __name__ == "__main__":
    rp.main()
