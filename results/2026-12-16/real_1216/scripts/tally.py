#!/usr/bin/env python3
"""plan.md의 값을 한 판의 기록에서 센다(운반 · 청소 · 부하). 안전 1(접촉)은 사용자 눈으로 본다.

    python3 tally.py --fleet fleet_TAG.jsonl --transport pode3 --bag <pode3 bag 폴더> --log <pode3 launch 로그> \
        --cleaner pode2 --cleaner-log <pode2 launch 로그> [--cpu <pode3 cpu csv>]
"""
import argparse
import bisect
import glob
import json
import math
import re
import sys
import time
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(ROOT / "results/2026-12-16/keeper_timed_s8/scripts"), str(ROOT / "pc/fleet_core"),
                str(ROOT / "tools/perf")]
from count import SHELF_Y, _seg, changes  # noqa: E402

BODY_M = 0.16  # 두 로봇 반지름의 합
# 관제가 세운 대기. 이 사건이 멈춤 앞 1 s부터 끝 사이에 있으면 까닭 있는 멈춤으로 따로 적는다
# (BLOCKED_WAIT는 로봇이 물건에 막혔다고 알린 것이라 빼지 않는다)
WAITS = {"LOCAL_YIELD", "DOCK_QUEUED", "ZONE_WAIT", "CLEAN_LINE_WAIT", "CLEAN_WAIT_ORDER",
         "CLEAN_YIELD", "DOCK_FRONT", "DOCKED"}
GAP = re.compile(r"line (\d+) \(([-\d.]+), ([-\d.]+)\)-\(([-\d.]+), ([-\d.]+)\)")
STAMP = re.compile(r"\[(\d{10}\.\d+)\]")


def hm(t):
    return time.strftime("%H:%M:%S", time.localtime(t))


def read_fleet(path):
    poses, events, orders = {}, [], []
    for line in open(path):
        r = json.loads(line)
        if r.get("in") == "on_robot_state":
            n, x, y, yaw, state = r["args"][:5]
            poses.setdefault(n, []).append((r["t"], x, y, yaw, state))
        elif r.get("out") == "EventOut":
            events.append((r["t"], r["robot"], r["code"], str(r["detail"])))
        elif r.get("out") == "ReportOrderCmd":
            orders.append((r["t"], r["order_id"], r["status"]))
    return poses, events, orders


def stills(rows, over_s, move_m, turn_rad, skip=()):
    """(시작, 끝, x, y, 상태): move_m · turn_rad 안에 over_s 넘게 서 있던 때."""
    out, a = [], None
    for r in [*rows, None]:
        if a is not None and (r is None or r[4] != a[4] or math.dist(r[1:3], a[1:3]) > move_m
                              or abs(math.remainder(r[3] - a[3], math.tau)) > turn_rad):
            if last[0] - a[0] > over_s and a[4] not in skip:
                out.append((a[0], last[0], a[1], a[2], a[4]))
            a = None
        if r is not None:
            a, last = a or r, r
    return out


def why(events, name, t0, t1):
    return sorted({c for t, n, c, _ in events if n == name and c in WAITS and t0 - 1 <= t <= t1})


def read_bag(folder, ns):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    want = {f"/{ns}/{k}": k for k in ("plan_kept", "cmd_vel", "amcl_pose")}
    out = {k: [] for k in want.values()}
    for f in sorted(glob.glob(f"{folder}/*.mcap"), key=lambda p: int(re.search(r"(\d+)\.mcap$", p).group(1))):
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=f, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        r.set_filter(rosbag2_py.StorageFilter(topics=list(want)))
        while r.has_next():
            topic, raw, n = r.read_next()
            m, k = deserialize_message(raw, get_message(types[topic])), want[topic]
            if k == "plan_kept":
                v = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
            elif k == "cmd_vel":
                tw = getattr(m, "twist", m)
                v = (tw.linear.x, tw.angular.z)
            else:
                v = (m.pose.pose.position.x, m.pose.pose.position.y)
            out[k].append((n / 1e9, v))
    return out


def drives(kept):
    """같은 목표(0.15 m)로 60 s 안에 이어진 요청끼리 묶는다."""
    out = []
    for t, way in kept:
        if len(way) < 2:
            continue
        if out and t - out[-1][-1][0] < 60 and math.dist(way[-1], out[-1][-1][1][-1]) < 0.15:
            out[-1].append((t, way))
        else:
            out.append([(t, way)])
    return out


def transport(a, poses, events):
    b = read_bag(a.bag, a.transport)
    print(f"\n## 운반 {a.transport}")
    total = side = 0
    for g in drives(b["plan_kept"]):
        found = changes(g)
        total, side = total + len(found), side + sum(c[4] for c in found)
        for t, d, x, y, s, old, new in found:
            print(f"- 길 바뀜 {hm(t)} {old:.2f} → {new:.2f} m, {d:.2f} m 벗어남, {x} → {y}{' *' if s else ''}")
    print(f"- **길 바뀐 횟수 {total} · 옆 통로로 갈아탄 횟수 {side}** (plan_kept {len(b['plan_kept'])}, "
          f"목표 {len(drives(b['plan_kept']))})")
    mine = poses.get(a.transport, [])
    gate = [r for r in mine if abs(r[2] - SHELF_Y) <= 0.30]
    stop = [s for s in stills(mine, 0.5, 0.005, 0.05, ("IDLE", "DOCKED")) if abs(s[3] - SHELF_Y) <= 0.30]
    free = [s for s in stop if not why(events, a.transport, s[0], s[1])]
    print(f"- 통로 입구 0.5 s 넘는 멈춤 {len(free)}번(관제 대기 {len(stop) - len(free)}번 따로): "
          + (", ".join(f"{hm(s[0])} {s[1] - s[0]:.1f} s ({s[2]:.2f}, {s[3]:.2f})" for s in free) or "없음"))
    stamps, off, over = [t for t, _ in b["plan_kept"]], [], 0
    for t, x, y, _, state in gate:
        i = bisect.bisect_right(stamps, t) - 1
        if state == "MOVING" and i >= 0 and t - stamps[i] < 2.0 and len(b["plan_kept"][i][1]) > 1:
            way = b["plan_kept"][i][1]
            off.append((t, min(_seg((x, y), p, q) for p, q in zip(way, way[1:]))))
    out = False
    for _, d in off:  # 4 cm를 넘으면 한 번, 2 cm 안으로 돌아와야 다음 한 번
        over += d > 0.04 and not out
        out = d > 0.04 or (out and d > 0.02)
    print(f"- 통로 입구 넘침(지킨 길에서 4 cm 넘게) {over}번, 최대 {100 * max((d for _, d in off), default=0):.1f} cm")
    go = [w for _, (v, w) in b["cmd_vel"] if v > 0.02 and abs(w) > 0.15]
    print(f"- 좌우 흔들림(회전 방향 바뀜) {sum(p * q < 0 for p, q in zip(go, go[1:]))}번")
    log = Path(a.log).read_text(errors="replace")
    steps = Counter(re.findall(r"no path, retry step '([^']*)'", log))
    fails = re.findall(r"\[(\d{10}\.\d+)\] \[\S*planner_server\]: \S+ plugin failed to plan", log)
    print(f"- 길 못 만듦 {len(fails)}번, D44 다시 짜기 {dict(steps) or '없음'}")
    for t, p, q in backups(b["cmd_vel"], b["amcl_pose"], [float(m) for m in re.findall(
            r"\[(\d{10}\.\d+)\][^\n]*no path, retry step 'backup'", log)]):
        print(f"  - 후진 {hm(t)} {p:.1f} s, {q:.3f} m(속도 명령 적분)")
    print(f"- 격리 {sum(n == a.transport and c == 'ROBOT_ISOLATED' for _, n, c, _ in events)}")


def backups(cmd, _, starts):
    """D44 후진 시작 뒤 15 s 안에 뒤로 간 시간과 거리."""
    for t0 in starts:
        rows = [(t, v) for t, (v, _) in cmd if t0 - 0.5 <= t <= t0 + 15]
        back = [(q[0] - p[0], -p[1]) for p, q in zip(rows, rows[1:]) if p[1] < -0.005 and q[0] - p[0] < 0.5]
        yield t0, sum(d for d, _ in back), sum(d * v for d, v in back)


def cleaner(a, poses, events):
    from fleet_core import coverage
    from fleet_core.fleet_map import load_fleet_map
    from fleet_core.traffic.zone.cleaning import CleanPlan
    name, other = a.cleaner, poses.get(a.transport, [])
    mine, ev = poses.get(name, []), [e for e in events if e[1] == name]
    print(f"\n## 청소 {name}")
    plan = CleanPlan(load_fleet_map("v7"))
    starts = [t for t, _, c, _ in ev if c == "CLEAN_LAP_START"]
    ends = [t for t, _, c, _ in ev if c in ("CLEAN_LAP_DONE", "CLEAN_LAPS_END")]
    for k, t0 in enumerate(starts):
        t1 = min([t for t in ends if t > t0], default=mine[-1][0])
        trail = []
        for t, x, y, *_ in mine:
            if t0 <= t <= t1 and (not trail or math.dist(trail[-1], (x, y)) > 0.01):
                trail.append((x, y))
        hit = coverage.covered_by(plan.grid, plan.params, [trail])
        lap = [(t, c, d) for t, _, c, d in ev if t0 <= t <= t1]
        n = Counter(c for _, c, _ in lap)
        left = [math.dist(*(lambda v: (v[:2], v[2:]))([float(g) for g in m.groups()[1:]])) for _, c, d in lap if c in ("CLEAN_SKIPPED", "CLEAN_GAP") and (m := GAP.match(d))]
        print(f"- 바퀴 {k + 1} ({hm(t0)}, {t1 - t0:.0f} s): **덮은 비율 "
              f"{float((hit & plan.free).sum() / plan.free.sum()):.3f}**, 건너뛴 줄 "
              f"{n['CLEAN_SKIPPED'] + n['CLEAN_LINE_SKIPPED']}(통째 {n['CLEAN_LINE_SKIPPED']}) · 남긴 길이 {sum(left):.2f} m, "
              f"물건 앞 멈춤 {n['CLEAN_AVOID_STOP']}, Nav2 돌아가기 {n['CLEAN_AVOID_AROUND'] + n['CLEAN_DETOUR']}"
              f"(실패 {n['CLEAN_DETOUR_FAILED']}), 주차 로봇 옆 남김 {n['CLEAN_GAP']}")
        for t, c, d in lap:
            if c in ("CLEAN_GAP", "CLEAN_DETOUR_FAILED", "CLEAN_AVOID_AROUND", "CLEAN_DETOUR"):
                print(f"  - {hm(t)} {c} {d[:130]}")
    for t, _, c, d in ev:
        if c == "CLEAN_GAP" and other and mine:
            near = [(math.dist(p[1:3], min(other, key=lambda q: abs(q[0] - p[0]))[1:3]), p[0])
                    for p in mine if t - 5 <= p[0] <= t + 40]
            if near:
                print(f"- 주차 로봇 옆({hm(t)}): 가장 좁은 몸 사이 틈 {100 * (min(near)[0] - BODY_M):.1f} cm ({hm(min(near)[1])})")
    print(f"- CLEAN_STUCK {sum(c == 'CLEAN_STUCK' for _, _, c, _ in ev)}")
    if a.cleaner_log:
        log = Path(a.cleaner_log).read_text(errors="replace").splitlines()
        t = sorted(float(m.group(1)) for s in log if "collision ahead" in s and (m := STAMP.search(s)))
        runs = [x for i, x in enumerate(t) if i == 0 or x - t[i - 1] > 1.0]
        print(f"- RPP collision ahead {len(t)}줄, 1 s로 묶은 정지 {len(runs)}번: {' '.join(map(hm, runs[:20]))}")


def main():
    ap = argparse.ArgumentParser()
    for k in ("fleet", "transport", "bag", "log", "cleaner"):
        ap.add_argument(f"--{k}", required=True)
    ap.add_argument("--cleaner-log")
    ap.add_argument("--cpu")
    a = ap.parse_args()
    poses, events, orders = read_fleet(a.fleet)
    print(f"# {Path(a.fleet).stem}\n\n- 주문 SHIPPED {sum(s == 'SHIPPED' for *_, s in orders)} / 보고 {len(orders)}")
    for n, rows in poses.items():
        for t0, t1, x, y, state in stills(rows, 10.0, 0.02, 0.1, ("IDLE", "DOCKED")):
            w = why(events, n, t0, t1)
            if state == "BLOCKED" or any(m == n and c == "BLOCKED_WAIT" and t0 - 1 <= t <= t1 for t, m, c, _ in events):
                w = []  # 물건에 막혀 선 것은 다른 대기가 겹쳐도 센다
            print(f"- 10 s 정지 {n} {hm(t0)} {t1 - t0:.0f} s {state} ({x:.2f}, {y:.2f}): {'뺌 ' + ' '.join(w) if w else '**셈**'}")
    transport(a, poses, events)
    cleaner(a, poses, events)
    if a.cpu:
        from cpu_summary import load, stats
        s = stats(*load(a.cpu))
        miss = len(re.findall(r"controller_server\]: Control loop missed its desired rate", Path(a.log).read_text(errors="replace")))
        print(f"\n## 부하 {a.transport}(판 전체)\n- 보드 평균 {s['board'][0]:.1f} % · p95 {s['board'][1]:.1f} %, "
              f"온도 최대 {s['temp_max']:.1f}, 소프트 제한 {s['soft_s']} s, 20 Hz 놓침 {miss}번")


if __name__ == "__main__":
    main()
