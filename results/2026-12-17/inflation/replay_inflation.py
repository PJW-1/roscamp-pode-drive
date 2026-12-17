#!/usr/bin/env python3
"""전역 팽창 후보를 실물 bag으로 견준다. 12-16 replay_planner.py의 재생 틀을 그대로 쓰고 변형만 팽창 값으로 바꾼다.

진짜 planner_server를 후보마다 하나씩 띄우고(1 cm 지도 · 금지 구역 · scan), 그 판에서 길을 짠 시각마다 같은 목표로 묻는다.
base2는 base와 설정이 같다(재생 잡음의 크기를 본다). lethal은 팽창 · 금지 구역이 없는 지도라 거리를 재는 데만 쓴다.
사용: ROS_DOMAIN_ID=<빈 도메인> replay_inflation.py <로봇> <bag 폴더> <launch 로그> <nav2_params.yaml> <지도 yaml>
      <keepout yaml> <결과 폴더>
AFTER=<초>를 주면 그 시각 뒤의 요청만 묻는다(나뉜 bag의 뒤쪽 파일을 이어서 볼 때. bag은 폴더로 준다).
"""
import copy
import json
import math
import os
import sys
import threading
import time

import numpy as np

robot = sys.argv.pop(1)
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../../2026-12-16/plan_fail_retry/cause"))
import replay_planner as rp  # noqa: E402

CANDIDATES = {"base": (15.0, 0.15), "base2": (15.0, 0.15), "c3_025": (3.0, 0.25),
              "c5_025": (5.0, 0.25), "c3_030": (3.0, 0.30), "c5_030": (5.0, 0.30)}
NEW_GOAL_GAP_S = 5.0  # 다시 짜기는 1 ~ 2 s 간격이다
AFTER = float(os.environ.get("AFTER", "0"))
rp.ROBOT = robot
rp.VARIANTS = (*CANDIDATES, "lethal")
original_params = rp.params_for


def params_for(variant, nav2, keepout):
    out = original_params("nokeep" if variant == "lethal" else "base", nav2, keepout)
    (planner, pv), (_, cv) = out.items()
    cm = copy.deepcopy(cv)
    p = cm["ros__parameters"]
    if variant == "lethal":
        p["plugins"] = [n for n in p["plugins"] if n != "inflation_layer"]
        p["update_frequency"] = p["publish_frequency"] = 5.0  # 움직이는 로봇 자리가 묵지 않게
    else:
        layer = p["inflation_layer"]
        layer["cost_scaling_factor"], layer["inflation_radius"] = CANDIDATES[variant]
    ns = f"/replay/{variant}"
    return {f"{ns}/planner_server": pv, f"{ns}/global_costmap/global_costmap": cm}


def ask_path(node, v, goal):
    """(상태, 길 점). 207(코스트맵 갱신 기다리다 시간 초과)은 길 없음이 아니라 다시 묻는다."""
    end = time.monotonic() + rp.ASK_S
    while True:
        g = rp.ComputePathToPose.Goal(goal=node._at(goal), planner_id="GridBased", use_start=False)
        handle = rp.wait(node.ask[v].send_goal_async(g))
        res = rp.wait(handle.get_result_async()) if handle and handle.accepted else None
        if res is None:
            return "no_answer", []
        points = [(round(p.pose.position.x, 4), round(p.pose.position.y, 4))
                  for p in res.result.path.poses]
        if res.status == 4 and points:
            return "ok", points
        if res.result.error_code != 207 or time.monotonic() > end:
            return f"fail{res.result.error_code}", []


class LateFails:
    """로그의 실패 줄 가운데 AFTER 뒤의 것."""

    def __init__(self, pattern):
        self.pattern = pattern

    def findall(self, text):
        return [found for found in self.pattern.findall(text) if float(found[0]) > AFTER]


def new_goals(folder, log):
    """새 goal의 첫 요청인 시각들(AFTER와 상관없이 모든 요청으로 정한다)."""
    every = [(float(t), (float(c), float(d)))
             for t, _, _, c, d in ALL_FAILS.findall(open(log, errors="replace").read())]
    every = sorted(every + all_plans(folder))
    return {t for n, (t, goal) in enumerate(every)
            if n == 0 or t - every[n - 1][0] > NEW_GOAL_GAP_S or math.dist(goal, every[n - 1][1]) > 0.06}


def ask_all(node, events, out):
    rows, firsts = [], new_goals(*sys.argv[1:3])
    with open(f"{out}/asks.jsonl", "w") as f:
        for n, (t, kind, goal) in enumerate(events):
            while node.now_s() < t:
                time.sleep(0.005)
            pose = node.pose()
            first = t in firsts
            if pose is None:
                print(f"{t:.2f}: no tf pose, skipped", flush=True)
                continue
            late, got = node.now_s() - t, {}
            jobs = [threading.Thread(target=lambda v=v: got.__setitem__(v, ask_path(node, v, goal)))
                    for v in CANDIDATES]
            for j in jobs:
                j.start()
            for j in jobs:
                j.join()
            m = node.grid["lethal"]
            info = m.info
            np.savez_compressed(f"{out}/grid_{n:03d}.npz",
                                lethal=np.packbits(np.array(m.data, np.int16) == 100),
                                size=(info.height, info.width), res=info.resolution,
                                origin=(info.origin.position.x, info.origin.position.y))
            row = dict(n=n, t=round(t, 2), late_s=round(late, 2), kind=kind, first=first,
                       pose=[round(c, 3) for c in pose], goal=[round(c, 3) for c in goal],
                       status={v: got[v][0] for v in CANDIDATES},
                       path={v: got[v][1] for v in CANDIDATES})
            f.write(json.dumps(row) + "\n")
            rows.append(dict(n=n, t=row["t"], late_s=row["late_s"], kind=kind, first=first,
                             **row["status"]))
            if kind == "fail":  # 실물 트리처럼 실패 뒤 전역 코스트맵을 비운다
                for v in rp.VARIANTS:
                    node.clear[v].call_async(rp.ClearEntireCostmap.Request())
    return rows


ALL_FAILS, all_plans = rp.FAIL, rp.plans_in
rp.params_for, rp.ask_all, rp.FAIL = params_for, ask_all, LateFails(rp.FAIL)
rp.plans_in = lambda folder: [found for found in all_plans(folder) if found[0] > AFTER]
if __name__ == "__main__":
    rp.main()
