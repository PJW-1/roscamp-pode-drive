#!/usr/bin/env python3
"""실물 판 프로필(real_1217.conf)을 그대로 켠 헤드리스 시연 주문 판. 기준은 README.md.

    python3 run_demo.py --seeds 241-243 --out round1             # 판정하는 판(물체 없음)
    python3 run_demo.py --seeds 241-243 --objects --out objects  # 기록만: 판 C의 물체 세 개를 둔 판
    CODE=<다른 작업 폴더> python3 run_demo.py ...                  # 그 폴더의 코드와 프로필로

관제 파라미터는 키트(conf.sh · fleet_params.sh)가 프로필에서 만든 파일을 그대로 읽는다. 로봇 쪽 스위치
(KEEPOUT_ESCAPE · CLEANER_NAV · AMCL_ALPHA · POSE_HOLD · VISION_LINK)는 가짜 로봇에 없어 여기서 보지 못한다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = Path(os.environ.get("CODE", HERE.parents[3])).resolve()
sys.path[:0] = [str(REPO / p) for p in ("pc/fleet_core", "sim/fake_robots")] + [str(HERE.parents[3] / "tools")]
ROBOTS, CLEANER, LAPS = {"pode1": "P-2", "pode2": "P-1", "pode3": "P-3"}, "pode2", 2  # 판 C의 자리
OBJECTS = ((0.90, 0.54, 0.03), (1.40, 0.684, 0.02), (1.38, 0.15, 0.03))  # 판 C의 물체 ① ② ③(중심, 반지름)
PAST = ((0.885, 0.475, 0.03), (1.40, 0.684, 0.02), (1.38, 0.11, 0.03))  # ① ③을 12-16 판에서 라이다에 찍힌 자리로
RES, OFF_M, LIMIT_S = 0.01, 0.03, 1800.0
KIT = """cd "$1/tools/real_pode/transport_cleaner" && export PROFILE=$PWD/real_1217.conf CONF="$1/results/2026-12-17/real_3robot/hosts.conf" &&
source ./conf.sh && source ./fleet_params.sh && make_params "$1/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$2" && echo "$PARAM_KEYS" """


def kit_params(out):
    """키트가 프로필에서 만든 관제 파라미터 파일. 돌려주는 것은 바꾼 키 글."""
    env = {k: os.environ[k] for k in ("HOME", "PATH", "LANG") if k in os.environ}
    got = subprocess.run(["bash", "-c", KIT, "_", str(REPO), str(out)], capture_output=True, text=True, env=env)
    if got.returncode:
        sys.exit(f"키트가 params를 거절함: {got.stdout}{got.stderr}")
    return got.stdout.strip().splitlines()[-1].strip()


def costmap(site, objects):
    """1 cm 치명 칸: 물체와, OFF_M 밖에 찍힌 진열대 · 바깥 벽(clean_avoid_fix2 판과 같은 모양)."""
    x0, y0, x1, y1 = site.bounds()
    ox, oy = x0 - 0.15, y0 - 0.15
    width, height = round((x1 - x0 + 0.3) / RES), round((y1 - y0 + 0.3) / RES)
    runs = []
    for j in range(height):
        for i in range(width):
            x, y = ox + (i + 0.5) * RES, oy + (j + 0.5) * RES
            if not (any(math.dist((x, y), (a, b)) <= r for a, b, r in objects)
                    or min(x - x0, x1 - x, y - y0, y1 - y) <= OFF_M
                    or any(a - OFF_M <= x <= c + OFF_M and b - OFF_M <= y <= d + OFF_M for a, b, c, d in site.shelves)):
                continue
            n = j * width + i
            if runs and sum(runs[-1]) == n:
                runs[-1][1] += 1
            else:
                runs.append([n, 1])
    return RES, ox, oy, width, height, [tuple(q) for q in runs]


def scene(objects):
    from fake_robots.world import Obstacle
    from fake_robots.world.runs import FollowRun
    from fake_robots.world.world import ZoneWorld
    from fleet_core.fleet_map import load_fleet_map
    grid, spots = costmap(load_fleet_map("v7"), objects), {(x, y) for x, y, _ in objects}

    class Demo(ZoneWorld):
        fed = 0

        def step(self):
            if self.t >= self.fed:  # 비용 지도는 1초에 한 장
                self.manager.on_costmap(CLEANER, *grid)
                self.fed += 1
            return super().step()

        def bodies(self, robot):  # 고정 경로를 달리는 청소 로봇은 물체를 스스로 보지 못한다(실물 설정)
            discs, bones = super().bodies(robot)
            if robot.name == CLEANER and isinstance(robot.run, FollowRun):
                discs = [d for d in discs if tuple(d[:2]) not in spots]
            return discs, bones

    return lambda **kw: Demo(injections=[Obstacle(*o) for o in objects], **kw)


def run(task):
    seed, objects, path = task
    from clean_share_sweep import body_gap  # 몸 네모 사이 틈(D13 판과 같은 셈)
    from fleet_core.common.params import load_params
    plan = yaml.safe_load((REPO / "sim/fake_robots/scenarios/real_three_orders.yaml").read_text(encoding="utf-8"))
    stock = sum((Counter(v) for v in plan["stock"].values()), Counter())  # 이 세계의 재고는 팔을 가르지 않는다
    w = scene(objects)(layout="v7", seed=seed, robots=dict(ROBOTS), params=load_params(path), cleaners=(CLEANER,),
                       rng_per_robot=True, orders=plan["orders"], stock=dict(stock), arm_s_per_item=plan["arm"]["seconds_per_item"],
                       swap_step_s=plan["arm"]["swap_seconds"] / 2, dock_s=plan["dock"]["duration_s"])
    gap, pairs, hits = math.inf, list(combinations(w.robots.values(), 2)), Counter()
    near, body = dict.fromkeys(w.robots, math.inf), w.params.robot_radius_m
    orders_t = laps_t = None
    seen = 0
    while w.t < LIMIT_S and not (orders_t and laps_t):
        w.step()
        orders_t = orders_t or (w.t if w.orders_done() else None)
        if any(e.code == "CLEAN_LAPS_END" for _, e in w.events[seen:]):
            laps_t = w.t
        seen = len(w.events)
        for a, b in pairs:
            if math.dist((a.x, a.y), (b.x, b.y)) < 0.5:
                g = body_gap((a.x, a.y, a.yaw), (b.x, b.y, b.yaw))
                gap, hits[f"{a.name}-{b.name}"] = min(gap, g), hits[f"{a.name}-{b.name}"] + (g <= 0)
        for n, r in w.robots.items():
            for x, y, rad in objects:
                near[n] = min(near[n], math.dist((r.x, r.y), (x, y)) - rad - body)
    ev = [(round(t, 1), e.robot, e.code, e.detail) for t, e in w.events]
    codes = Counter(c for _, _, c, _ in ev)
    return {"seed": seed, "t_end": round(w.t, 1), "orders_t": orders_t, "laps_t": laps_t,
            "shipped": len({r.order_id for r in w.central.reports if r.status == "SHIPPED"}), "orders": len(plan["orders"]),
            "violations": [f"{v.code} {v.robot} {v.t:.1f} {v.detail}"[:160] for v in w.violations],
            "touch": {k: v for k, v in hits.items() if v}, "min_body_gap": round(gap, 4),
            "object_gap": {n: round(d, 4) for n, d in near.items()} if objects else {},
            "laps": codes["CLEAN_LAP_DONE"], "isolated": [e for e in ev if e[2] == "ROBOT_ISOLATED" or "ISOLATED" in str(e[3])],
            "covered": re.findall(r"covered ([\d.]+)", " ".join(d for *_, c, d in ev if c == "CLEAN_LAP_DONE")),
            "guard_stops": w.guard_stops, "codes": dict(codes), "events": ev}


def judge(runs):
    """판마다 기준 다섯 개. 새 위반은 위반이 하나도 없으면 0이고, 있으면 합치기 전 코드의 같은 seed와 견줘야 한다."""
    rows = ["| seed | 접촉 | 주문 출고 | 위반 | 청소 바퀴 | 격리 | 판정 |", "|" + "---|" * 7]
    ok_all = True
    for r in runs:
        hit = [f"{k} {v}걸음" for k, v in r["touch"].items()] + [f"{n} 물체 {d * 100:.1f} cm" for n, d in r["object_gap"].items() if d < 0]
        ok = not hit and r["shipped"] == r["orders"] and not r["violations"] and r["laps"] >= LAPS and not r["isolated"]
        ok_all &= ok
        rows.append(f"| {r['seed']} | {', '.join(hit) or 0} | {r['shipped']}/{r['orders']} | {len(r['violations'])} | "
                    f"{r['laps']}/{LAPS} | {len(r['isolated'])} | {'합격' if ok else '**미달**'} |")
    rows += ["", "| seed | 주문 끝 s | 청소 끝 s | 덮은 비율 | 로봇 사이 최소 몸 틈 m | 물체와 최소 틈 m | 양보 | 막힘(STUCK) | 포기한 줄 "
             "| 가장자리 다리 끝냄/미룸/포기 | 물체 앞 멈춤 |", "|" + "---|" * 11]
    for r in runs:
        c, edge = r["codes"], [(k, d) for _, _, k, d in r["events"] if d.startswith("edge ")]
        rows.append(f"| {r['seed']} | {r['orders_t'] or '-'} | {r['laps_t'] or '-'} | {' · '.join(r['covered'])} | {r['min_body_gap']} | "
                    + (", ".join(f"{n} {d}" for n, d in r["object_gap"].items()) or "-")
                    + f" | {c.get('CLEAN_YIELD', 0)} | {c.get('CLEAN_STUCK', 0)} | {c.get('CLEAN_LINE_SKIPPED', 0)} | {c.get('CLEAN_EDGE_LEG_DONE', 0)}/"
                    f"{sum(k == 'CLEAN_LINE_DEFERRED' for k, _ in edge)}/{sum(k == 'CLEAN_LINE_SKIPPED' for k, _ in edge)} | {c.get('CLEAN_AVOID_STOP', 0)} |")
    rows += ["", *(f"- seed {r['seed']} 위반: {v}" for r in runs for v in r["violations"]),
             *(f"- seed {r['seed']} 격리: {v}" for r in runs for v in r["isolated"])]
    return "\n".join(rows), ok_all


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="241-243")
    ap.add_argument("--objects", nargs="?", const="plan", choices=("plan", "past"))
    ap.add_argument("--set", action="append", default=[], help="기록용 견주기: 관제 키=값")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out")
    a = ap.parse_args()
    lo, _, hi = a.seeds.partition("-")
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "fleet_params.yaml"
        keys = kit_params(path)
        text = path.read_text(encoding="utf-8")
        for k, v in (s.split("=", 1) for s in a.set):
            text, n = re.subn(rf"(?m)^{k}: *[^ #\n]+", f"{k}: {v}", text)
            assert n == 1, k
        path.write_text(text, encoding="utf-8")
        tasks = [(s, {None: (), "plan": OBJECTS, "past": PAST}[a.objects], str(path)) for s in range(int(lo), int(hi or lo) + 1)]
        with ProcessPoolExecutor(a.jobs) as pool:
            runs = list(pool.map(run, tasks))
    rev = subprocess.run(["git", "-C", str(REPO), "describe", "--always", "--dirty", "--abbrev=9", "--exclude=*"], capture_output=True, text=True).stdout.strip()
    table, ok = judge(runs)
    out = f"코드 {rev}, { {None: '물체 없음', 'plan': '물체 세 개', 'past': '물체 세 개(12-16 자리)'}[a.objects]}, 프로필이 바꾼 관제 키: {keys}{' / 더 바꿈: ' + ' '.join(a.set) if a.set else ''}\n\n{table}"
    print(out)
    if a.out:
        (HERE / f"{a.out}.md").write_text(out + "\n", encoding="utf-8")
        (HERE / f"{a.out}.json").write_text(json.dumps(runs, ensure_ascii=False), encoding="utf-8")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
