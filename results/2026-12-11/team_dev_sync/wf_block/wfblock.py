"""W_F 앞 자리와 남쪽 통로 '사람'(정지 원 장애물)이 Q2 길을 닫는 시간을 헤드리스로 잰다.

python3 wfblock.py TREE OUT.jsonl  (씨드, 자리, 시간 묶음을 한 프로세스에서 차례로 돈다)
팀 코드는 읽기만 한다. 장면은 hall_obstacle 상황에서 장애물만 바꾼다.
"""
import json
import math
import sys
import time
from dataclasses import replace

from fake_robots.world.avoid import PERFECT
from fake_robots.world.block_watch import BlockWatch
from fake_robots.world.injections import Obstacle
from fake_robots.world.nav_goal import plan_around
from fake_robots.world.situations import build
from fake_robots.world.table import default_manager
from fake_robots.world.world import ZoneWorld

LAYOUT = "v7"
DOCK_RECT = (1.78, 0.395, 1.98, 0.63)  # WORK 도크 구역(v7 지도)
PROBE_DT = 0.5
AFTER_S = 30.0  # 사람이 떠난 뒤 더 보는 시간
STILL_M = 0.01


def in_dock(x, y):
    x0, y0, x1, y1 = DOCK_RECT
    return x0 <= x <= x1 and y0 <= y <= y1


def one(tree, seed, pos, t0, dur):
    s = build("hall_obstacle", LAYOUT).for_mode(PERFECT)
    obs = Obstacle(pos[0], pos[1], 0.05, t0, t0 + dur)
    s = replace(s, injections=[obs])
    w = ZoneWorld(LAYOUT, seed=seed, robots=s.robots, orders=s.orders, injections=s.injections,
                  manager_factory=default_manager, avoid_mode=PERFECT, local_yield=True)
    w.block_watch = BlockWatch(w, s.injections)
    site = w.site
    start, q2 = site.node_pose("E-2")[:2], site.node_pose("Q2")[:2]
    wf = site.node_pose("W_F")[:2] if "W_F" in site.nodes else None
    t1 = t0 + dur
    way = plan_around(w.space, w.radius, start, q2, [(obs.x, obs.y, obs.radius)])
    south_blocked = way is not None and max(p[1] for p in way) > 0.45  # 사람만 있을 때 북쪽으로 돈다
    samples = []  # (t, open, open_without_dock_robots, dock_robot_at)
    next_probe = t0
    seen = 0
    events = []
    last_move = {}
    prev = {}
    all_still_since, max_all_still = None, 0.0
    pos_at_t1 = None
    resume = {}
    blocked_in_window = set()
    finished_t = None
    while w.t < s.timeout_s:
        w.step()
        w.block_watch.step()
        t = w.t
        robots = {n: (r.x, r.y) for n, r in w.robots.items()}
        moved = any(math.dist(p, prev.get(n, p)) > 1e-4 for n, p in robots.items())
        prev = robots
        if moved:
            all_still_since = None
        else:
            all_still_since = t if all_still_since is None else all_still_since
            max_all_still = max(max_all_still, t - all_still_since)
        while seen < len(w.events):
            te, e = w.events[seen]
            seen += 1
            events.append((round(te, 1), e.robot, e.code, e.detail))
            if e.code == "BLOCKED" or "BLOCKED" in str(e.detail)[:20]:
                if t0 <= te <= t1:
                    blocked_in_window.add(e.robot)
        if pos_at_t1 is None and t >= t1:
            pos_at_t1 = dict(robots)
        if pos_at_t1 is not None:
            for n in blocked_in_window:
                if n not in resume and math.dist(robots[n], pos_at_t1[n]) > 0.05:
                    resume[n] = round(t - t1, 1)
        if t0 <= t <= t1 + AFTER_S and t >= next_probe:
            next_probe += PROBE_DT
            obs_now = [(obs.x, obs.y, obs.radius)] if t < t1 else []

            def path(skip=None, with_obs=True):
                o = [(x, y, w.radius) for n, (x, y) in robots.items() if n != skip]
                return plan_around(w.space, w.radius, start, q2, o + (obs_now if with_obs else [])) is not None
            ok = path()
            dock = [(n, x, y) for n, (x, y) in robots.items() if in_dock(x, y)]
            ok_wo = ok
            why = ""
            if not ok:
                rest = [(x, y, w.radius) for n, (x, y) in robots.items() if not in_dock(x, y)]
                ok_wo = bool(dock) and plan_around(w.space, w.radius, start, q2, rest + obs_now) is not None
                needs_obs = bool(obs_now) and path(with_obs=False)
                blockers = [f"{n}@{label(site, x, y)}" for n, (x, y) in robots.items() if path(skip=n)]
                if not blockers:
                    blockers = ["all:" + ",".join(f"{n}@{label(site, x, y)}" for n, (x, y) in robots.items())]
                why = ("obs+" if needs_obs else "") + "|".join(blockers)
            # W_F 몫만: 사람 + WORK 도크 구역 로봇만 두고 길이 닫히나(다른 로봇은 뺀다)
            dock_closed = bool(obs_now) and bool(dock) and plan_around(
                w.space, w.radius, start, q2, [(x, y, w.radius) for _, x, y in dock] + obs_now) is None
            at = ""
            for n, x, y in dock:
                if wf and math.dist((x, y), wf) < 0.03:
                    at = "W_F"
                elif not at:
                    at = "W" if math.dist((x, y), site.node_pose("W")[:2]) < 0.03 else "dock"
            samples.append((round(t, 1), ok, ok_wo, at, why, dock_closed))
        if finished_t is None and w.orders_done():
            finished_t = round(t, 1)
        if finished_t is not None and t >= t1 + AFTER_S:
            break
    closed_in = [x for x in samples if x[0] < t1 and not x[1]]
    closed_dock = [x for x in closed_in if x[2]]
    closed_wf = [x for x in closed_dock if x[3] == "W_F"]
    dock_only = [x for x in samples if x[5]]
    dock_only_wf = [x for x in dock_only if x[3] == "W_F"]
    after = [x for x in samples if x[0] >= t1]
    first_open_after = next((round(x[0] - t1, 1) for x in after if x[1]), None)
    codes = {}
    for _, _, c, _ in events:
        codes[c] = codes.get(c, 0) + 1
    viol = {}
    i5_dock = 0
    for v in w.violations:
        if v.code == "I5_STANDING" and ("WORK_DOCK" in v.detail or "OUT_DOCK" in v.detail):
            i5_dock += 1
        else:
            viol[v.code] = viol.get(v.code, 0) + 1
    return dict(
        tree=tree, seed=seed, pos=pos, t0=t0, dur=dur,
        closed_s=len(closed_in) * PROBE_DT,
        closed_dock_s=len(closed_dock) * PROBE_DT,
        closed_wf_s=len(closed_wf) * PROBE_DT,
        dock_only_closed_s=len(dock_only) * PROBE_DT,
        dock_only_closed_wf_s=len(dock_only_wf) * PROBE_DT,
        dock_only_at=sorted({x[3] for x in dock_only}),
        wf_occupied_in_window_s=sum(1 for x in samples if x[0] < t1 and x[3] == "W_F") * PROBE_DT,
        south_blocked=south_blocked,
        open_after_s=first_open_after,
        closed_after_s=sum(1 for x in after if not x[1]) * PROBE_DT,
        blocked_robots=sorted(blocked_in_window), resume_after_t1=resume,
        deadlock=codes.get("DEADLOCK_SEEN", 0),
        max_all_still_s=round(max_all_still, 1),
        finished=w.central.finished, total=w.central.total, finished_t=finished_t,
        codes=codes, viol=viol, i5_dock=i5_dock,
        closed_spans=spans(samples, t1),
        events=[e for e in events if t0 - 1 <= e[0] <= t1 + AFTER_S],
    )


def label(site, x, y):
    n = min(site.nodes, key=lambda k: math.dist((x, y), site.node_pose(k)[:2]))
    d = math.dist((x, y), site.node_pose(n)[:2])
    return n if d < 0.03 else f"{n}~{d:.2f}"


def spans(samples, t1):
    out, cur = [], None
    for t, ok, ok_wo, at, why, _ in samples:
        key = None if ok else why
        if cur and cur[2] == key:
            cur[1] = t
        else:
            if cur and cur[2]:
                out.append(cur)
            cur = [t, t, key]
    if cur and cur[2]:
        out.append(cur)
    return out


if __name__ == "__main__":
    tree, out = sys.argv[1], sys.argv[2]
    seeds = [int(x) for x in sys.argv[3].split(",")]
    scenes = json.loads(sys.argv[4])  # [[x, y, t0, dur], ...]
    with open(out, "a") as f:
        for seed in seeds:
            for x, y, t0, dur in scenes:
                a = time.time()
                r = one(tree, seed, (x, y), t0, dur)
                r["wall_s"] = round(time.time() - a, 1)
                f.write(json.dumps(r, ensure_ascii=False) + "\n")
                f.flush()
                print(tree, seed, (x, y), t0, dur, "closed", r["closed_s"], "dock", r["closed_dock_s"],
                      "wf", r["closed_wf_s"], "donly", r["dock_only_closed_s"], r["dock_only_closed_wf_s"], "south_blk", r["south_blocked"], "fin", r["finished_t"], f"{r['finished']}/{r['total']}",
                      "dl", r["deadlock"], "wall", r["wall_s"], flush=True)
