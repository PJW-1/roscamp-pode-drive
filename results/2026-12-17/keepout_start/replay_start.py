#!/usr/bin/env python3
"""8단계 pode3 bag을 진짜 planner_server에 틀고, 실패 · 성공 시각마다 같은 목표로 길을 묻는다(끔 · 켬 나란히).

    ROS_DOMAIN_ID=<빈 도메인> python3 replay_start.py <bag 폴더> <launch 로그> <nav2_params.yaml> <지도> <keepout> <결과 폴더>

끔은 실물 설정 그대로, 켬은 keepout 필터의 override_lethal_cost만 더한 것이다. 나머지 흐름은
../../2026-12-16/plan_fail_retry/cause/replay_planner.py 그대로다. 길마다 금지 구역 칸을 지나는지도 센다.
"""
import csv
import math
import sys
import threading
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "2026-12-16/plan_fail_retry/cause"))
import replay_planner as rp  # noqa: E402

rp.VARIANTS = ("off", "on")
old_params = rp.params_for


def params_for(variant, nav2, keepout):
    out = old_params("base", nav2, keepout)
    if variant == "on":
        cm = next(v for k, v in out.items() if k.endswith("global_costmap"))
        cm["ros__parameters"]["keepout_filter"]["override_lethal_cost"] = True
    return {k.replace("/base/", f"/{variant}/"): v for k, v in out.items()}


class Mask:
    """금지 구역 그림. 검은 칸이 금지다."""

    def __init__(self, path):
        info = yaml.safe_load(open(path))
        data = (Path(path).parent / info["image"]).read_bytes()
        self.w, self.h = (int(v) for v in data.split(b"\n")[1].split())
        self.cells = data[-self.w * self.h:]
        self.res, (self.ox, self.oy) = info["resolution"], info["origin"][:2]

    def shut(self, x, y):
        i, j = math.floor((x - self.ox) / self.res), math.floor((y - self.oy) / self.res)
        return 0 <= i < self.w and 0 <= j < self.h and self.cells[(self.h - 1 - j) * self.w + i] == 0


def crossing(mask, path):
    """(출발 구간 길이 m, 그 밖에서 금지 구역을 지나는 길이 m). 출발 구간: 처음 금지 구역을 벗어날 때까지."""
    step, first, later, out = mask.res / 4, 0.0, 0.0, not mask.shut(*path[0])
    for a, b in zip(path, path[1:]):
        n = max(1, math.ceil(math.dist(a, b) / step))
        for k in range(1, n + 1):
            q = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            if not mask.shut(*q):
                out = True
            elif out:
                later += math.dist(a, b) / n
            else:
                first += math.dist(a, b) / n
    return first, later


class Asker(rp.Asker):
    def plan(self, v, goal, start=None):
        g = rp.ComputePathToPose.Goal(goal=self._at(goal), planner_id="GridBased", use_start=False)
        self.path[v] = []
        handle = rp.wait(self.ask[v].send_goal_async(g))
        res = rp.wait(handle.get_result_async()) if handle is not None and handle.accepted else None
        if res is None:
            return "no_answer"
        self.path[v] = [(p.pose.position.x, p.pose.position.y) for p in res.result.path.poses]
        return "ok" if res.status == 4 and self.path[v] else f"fail{res.result.error_code}"

    path = {}


def ask_all(node, events, out):
    mask, rows = Mask(sys.argv[5]), []
    with open(f"{out}/paths.txt", "w") as paths:
        for t, kind, goal in events:
            while node.now_s() < t:
                time.sleep(0.005)
            pose = node.pose()
            if pose is None:
                print(f"{t:.2f}: no tf pose, skipped", flush=True)
                continue
            row = dict(kind=kind, t=f"{t:.2f}", late_s=f"{node.now_s() - t:.2f}", x=f"{pose[0]:.3f}", y=f"{pose[1]:.3f}",
                       yaw_deg=round(math.degrees(pose[2])), goal=f"{goal[0]:.2f} {goal[1]:.2f}", in_mask=int(mask.shut(*pose[:2])))

            def ask(v, row=row, goal=goal):
                end = time.monotonic() + rp.ASK_S
                while True:
                    row[f"plan_{v}"] = node.plan(v, goal)
                    if row[f"plan_{v}"] != "fail207" or time.monotonic() > end:
                        return
            jobs = [threading.Thread(target=ask, args=(v,)) for v in rp.VARIANTS]
            for j in jobs:
                j.start()
            for j in jobs:
                j.join()
            for v in rp.VARIANTS:
                row[f"cell_{v}"] = node.cost(v, *pose[:2])
                first, later = crossing(mask, node.path[v]) if node.path[v] else ("", "")
                row[f"start_m_{v}"] = first if first == "" else f"{first:.3f}"
                row[f"later_m_{v}"] = later if later == "" else f"{later:.3f}"
                paths.write(f"{t:.2f} {v} " + " ".join(f"{x:.3f},{y:.3f}" for x, y in node.path[v]) + "\n")
            if kind == "fail":
                for v in rp.VARIANTS:  # 실물 트리처럼 실패 뒤 전역 코스트맵을 비운다
                    node.clear[v].call_async(rp.ClearEntireCostmap.Request())
            rows.append(row)
            print(row, flush=True)
    return rows


def tally(path):
    """replay_events.csv를 기준대로 센다."""
    rows = list(csv.DictReader(open(path)))
    for kind, name in (("fail", "실물에서 실패한 때"), ("plan", "실물에서 길이 나온 때")):
        q = [r for r in rows if r["kind"] == kind]
        for where, s in (("금지 구역 안", [r for r in q if r["in_mask"] == "1"]), ("금지 구역 밖", [r for r in q if r["in_mask"] == "0"])):
            print(f"{name}, 로봇이 {where}: {len(s)}번")
            for v in rp.VARIANTS:
                bad = [r for r in s if r[f"plan_{v}"] != "ok"]
                over = [r for r in s if r[f"later_m_{v}"] and float(r[f"later_m_{v}"]) > 0]
                start = [float(r[f"start_m_{v}"]) for r in s if r[f"start_m_{v}"]]
                print(f"  {'켬' if v == 'on' else '끔'}: 길 못 만듦 {len(bad)}, 출발 구간 밖에서 금지 구역을 지나는 길 {len(over)}"
                      f", 출발 구간 최대 {max(start, default=0):.3f} m")


if __name__ == "__main__":
    if len(sys.argv) == 2:
        tally(sys.argv[1])
    else:
        rp.params_for, rp.Asker, rp.ask_all = params_for, Asker, ask_all
        rp.main()
