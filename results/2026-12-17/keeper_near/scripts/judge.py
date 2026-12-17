# ---- 재생 결과 세기:  judge.py <runs 폴더> <푼 bag 폴더> > tables.md  (못 쓰는 판 이름만: judge.py bad <runs> <bags>) ----
# 기준은 ../README.md. 길 바뀜 · 옆 통로는 keeper_timed_s8의 count.py를 그대로 쓴다
import bisect
import glob
import json
import math
import sys
from pathlib import Path as File

import rosbag2_py
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

HERE = File(__file__).resolve()
sys.path[1:1] = [str(HERE.parents[3] / "2026-12-16/keeper_timed_s8/scripts"), str(HERE.parents[4] / "pode/pode_plan_keep")]
from count import back_and_forth, changes  # noqa: E402
from drives import CELLS, DRIVES, PHASES, RUNS  # noqa: E402
from pode_plan_keep.route import Grid, check_route, distance_ahead  # noqa: E402

NEAR_M, STEP_S, LIMIT_S, MORE = 0.5, 0.05, 1.5, 1.2
ENDS = {"new": "새 길을 받음", "fail": "길 못 만듦(키퍼가 길을 지움)", "clear": "막힘이 사라짐", "far": "0.5 m 밖으로 나감",
        "end": "달림 끝"}


def messages(uri, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    while r.has_next():
        topic, raw, n = r.read_next()
        yield topic, n / 1e9, deserialize_message(raw, topics[topic])


def _compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def poses(bag, me):
    """bag의 tf로 map 위 로봇 자리: (시각들, 자리들)."""
    last, times, out = {}, [], []
    for _, t, msg in messages(bag, {f"/{me}/tf": TFMessage}):
        for f in msg.transforms:
            q, p = f.transform.rotation, f.transform.translation
            last[f.header.frame_id, f.child_frame_id] = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        chain = last.get(("map", "odom")), last.get(("odom", "base_footprint"))
        if None not in chain:
            times.append(t)
            out.append(_compose(*chain)[:2])
    return times, out


def grid_of(m):
    i = m.info
    return Grid(i.origin.position.x, i.origin.position.y, 0.0, i.resolution, i.width, i.height, m.data)


def near_blocks(drive_end, plans, kept, grids, fails, where, near_m=NEAR_M, skip_m=0.0):
    """가까운 막힘마다 (생긴 때, 걸린 시간, 끝난 까닭, 처음 거리, skip_m 안으로 들어온 때 또는 None).
    생김: 키퍼가 낸 길의 남은 부분이, 그 길을 낸 뒤에 온 전역 지도에서 near_m 안(길을 따라)에 막힘이 보인 때.
    skip_m보다 가까이서 처음 보인 막힘은 세지 않는다. 세기 시작한 막힘은 그 안으로 들어와도 끝까지 잰다.
    지킨 길을 다시 낸 것은 새 길이 아니다. 새 길은 그때의 plan과 plan_kept가 같은 길이다."""
    fresh = [(t, w) for t, w in kept if any(abs(t - s) < 1.0 and w == p for s, p in plans)]
    marks = sorted([(t, 0, w) for t, w in fresh] + [(t, 1, None) for t in fails] + [(t, 2, g) for t, g in grids],
                   key=lambda m: m[:2])
    out, way, grid, since, first, inside, i = [], None, None, None, None, None, 0

    def close(t, why):
        nonlocal since
        if since is not None:
            out.append((since, t - since, why, first, inside))
        since = None

    def check(t):
        nonlocal since, first, inside
        if way is None or grid is None or len(way) < 2:
            return
        x, y = where(t)
        k = min(range(len(way)), key=lambda j: math.dist(way[j], (x, y)))
        found = check_route(grid, way[k:])
        if isinstance(found, tuple) and found[2] is None:
            raise ValueError(f"길이 지도 밖으로 나감: {t}")  # 값 99 이상만 막힘으로 센다
        ahead = distance_ahead(way[k:], found)
        if ahead is None or ahead > near_m:
            close(t, "clear" if ahead is None else "far")
        elif since is None and ahead >= skip_m:
            since, first, inside = t, ahead, None
        elif since is not None and inside is None and ahead < skip_m:
            inside = t

    # 일이 생긴 때마다 바로 보고, 그 사이는 STEP_S마다 본다(로봇이 다가감)
    t = marks[0][0] if marks else drive_end
    while t <= drive_end:
        while i < len(marks) and marks[i][0] <= t:
            s, kind, what = marks[i]
            i += 1
            if kind == 0:
                close(s, "new")
                way, grid = what, None  # 새 길은 그 뒤에 온 지도로만 본다
            elif kind == 1:
                close(s, "fail")
                way = None
            else:
                grid = what
                check(s)
        check(t)
        t += STEP_S
    close(drive_end, "end")
    return out


def load(name, me):
    topics = {f"/{me}/plan": Path, f"/{me}/plan_kept": Path, f"/{me}/global_costmap/costmap": OccupancyGrid}
    plans, kept, grids = [], [], []
    for topic, t, msg in messages(glob.glob(name + "/*.mcap")[0], topics):
        if topic.endswith("costmap"):
            grids.append((t, grid_of(msg)))
        else:
            way = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            (kept if topic.endswith("plan_kept") else plans).append((t, way))
    return plans, kept, grids


def followed(kept, grids):
    """막힌 길을 따라간 시간들(거리와 상관없이, D24의 세는 법): 막힌 길을 낸 첫 요청부터 막히지 않은 길을 낸 요청까지."""
    out, since = [], None
    for t, way in kept:
        last = [g for s, g in grids if s <= t]
        bad = bool(last) and isinstance(check_route(last[-1], way), tuple)
        if bad and since is None:
            since = t
        elif not bad and since is not None:
            out.append(t - since)
            since = None
    return out + ([kept[-1][0] - since] if since is not None else [])


def look(runs, bags, cells=CELLS, skip_m=0.0):
    rows, bad, where = {}, [], {}
    for run, (_, me, *_) in RUNS.items():
        times, at = poses(f"{bags}/{run}_robot.mcap", me)
        where[run] = lambda t, times=times, at=at: at[max(0, bisect.bisect_right(times, t) - 1)]
    for drive, (run, first, last, _) in DRIVES.items():
        for cell, *_ in cells:
            for p in PHASES:
                short = f"{cell}_{drive}_p{str(p).replace('.', '')}"
                name = f"{runs}/{short}"
                if not File(name + ".json").exists():
                    bad.append((short, "결과 없음"))
                    continue
                info = json.load(open(name + ".json"))
                plans, kept, grids = load(name, RUNS[run][1])
                stamps = [first] + [t for t, _ in grids if first < t <= last] + [last]
                gap, want = max(b - a for a, b in zip(stamps, stamps[1:])), math.floor(last - first - p) + 1
                for why, hit in (("시작 못 함", not info["valid"]), ("요청 빠짐", len(info["asks"]) < want - 1),
                                 (f"입력 늦음 {info['play_late_max_s']:.2f} s", info["play_late_max_s"] > 0.2),
                                 (f"지도 끊김 {gap:.1f} s", gap > 3.0)):
                    if hit:
                        bad.append((short, why))
                log = open(name + ".log").read()
                asks = info["asks"]
                # 지도를 지우고 바로 다시 물어 길이 나온 요청은 새 길을 받은 때로 끝난다
                fails = [a["t"] + a["took"] for a in asks if not a["ok"] and not a["again"]]
                end = asks[-1]["t"] + asks[-1]["took"] if asks else last
                rows[cell, drive, p] = dict(
                    near=near_blocks(end, plans, kept, grids, fails, where[run], skip_m=skip_m), found=changes(kept),
                    body=near_blocks(end, plans, kept, grids, fails, where[run], near_m=skip_m - 1e-9) if skip_m else [],
                    back=back_and_forth(kept), asks=len(asks), fail=sum(not a["ok"] for a in asks), follow=followed(kept, grids),
                    early=log.count("within near_block_m"), gap=info["costmap_gap_p50_s"], late=info["play_late_max_s"])
    return rows, bad


def spread(values):
    v = sorted(values)
    return "-" if not v else f"{len(v)}번, 중앙 {v[len(v) // 2]:.2f} · 90 % {v[min(len(v) - 1, int(len(v) * 0.9))]:.2f} · 최대 {v[-1]:.2f}"


def main():
    rows, bad = look(*sys.argv[-2:])
    if sys.argv[1] == "bad":
        print("\n".join(sorted({n for n, _ in bad})))
        return
    print(f"못 쓰는 판 {len({n for n, _ in bad})} {bad}\n")
    total = {}
    print("| 칸 | 가까운 막힘(번) | 새 길 받기까지 s(끝난 까닭과 상관없이) | 길 바뀜 | 옆 통로 갈아탐 | 길 못 만듦 / 요청 | 10 s 안에 되돌아감 | 기다리지 않고 바꿈 |")
    print("|---|---|---|---|---|---|---|---|")
    for cell, label, _ in CELLS:
        mine = [r for (c, *_), r in rows.items() if c == cell]
        near = [e for r in mine for e in r["near"]]
        n = dict(near=near, change=sum(len(r["found"]) for r in mine), side=sum(c[4] for r in mine for c in r["found"]),
                 fail=sum(r["fail"] for r in mine), follow=[x for r in mine for x in r["follow"]])
        total[cell] = n
        print(f"| {label} | {len(near)} | {spread([e[1] for e in near])} | {n['change']} | {n['side']} | "
              f"{n['fail']} / {sum(r['asks'] for r in mine)} | {sum(r['back'] for r in mine)} | {sum(r['early'] for r in mine)} |")
    off, on = total["off"], total["on"]
    worst = max((e[1] for e in on["near"]), default=0.0)
    print("\n## 판정\n\n| 기준 | 끔 | 켬 | 결과 |\n|---|---|---|---|")
    print(f"| 1. 가까운 막힘 → 새 길, 켬 최대 {LIMIT_S} s 이하 | {max((e[1] for e in off['near']), default=0.0):.2f} s | {worst:.2f} s | "
          f"{'합격' if worst <= LIMIT_S else '미달'} |")
    for k, name in (("change", "2. 길 바꾼 횟수, 켬 ≤ 끔 × 1.2"), ("side", "2. 옆 통로 갈아탐, 켬 ≤ 끔 × 1.2"), ("fail", "3. 길 못 만듦, 켬 ≤ 끔 × 1.2")):
        print(f"| {name} | {off[k]} | {on[k]} | {'합격' if on[k] <= MORE * off[k] + 1e-9 else '미달'} |")
    if bad or not off["near"]:
        print("\n**판정 못 함**: " + ("못 쓰는 판이 있다" if bad else "끔에서 가까운 막힘이 한 번도 없다"))
    print("\n## 가까운 막힘이 끝난 까닭\n\n| 칸 | " + " | ".join(ENDS.values()) + " |\n|---|" + "---|" * len(ENDS))
    for cell, label, _ in CELLS:
        print(f"| {label} | " + " | ".join(spread([e[1] for e in total[cell]["near"] if e[2] == k]) for k in ENDS) + " |")
    print("\n## 막힌 길을 따라간 시간(거리와 상관없이, D24의 세는 법) s\n")
    for cell, label, _ in CELLS:
        print(f"- {label}: {spread(total[cell]['follow'])}")
    print("\n## 판마다(늦춤 다섯의 합)\n\n| 달림 | 가까운 막힘 끔 → 켬 | 그 최대 s | 길 바뀜 | 옆 통로 | 길 못 만듦 |\n|---|---|---|---|---|---|")
    for d in DRIVES:
        a, b = ([r for (c, e, _), r in rows.items() if (c, e) == (cell, d)] for cell in ("off", "on"))
        tell = lambda f: f"{f(a)} → {f(b)}"  # noqa: E731
        print(f"| {d} | {tell(lambda x: sum(len(r['near']) for r in x))} | "
              f"{tell(lambda x: format(max((e[1] for r in x for e in r['near']), default=0.0), '.2f'))} | "
              f"{tell(lambda x: sum(len(r['found']) for r in x))} | {tell(lambda x: sum(c[4] for r in x for c in r['found']))} | "
              f"{tell(lambda x: sum(r['fail'] for r in x))} |")
    print("\n## 켬에서 오래 걸린 가까운 막힘 10개\n")
    long = sorted(((e, d, p) for (c, d, p), r in rows.items() if c == "on" for e in r["near"]), key=lambda x: -x[0][1])
    for (t, took, why, ahead, _), d, p in long[:10]:
        print(f"- {d} 늦춤 {p}: 첫 요청 뒤 {t - DRIVES[d][1]:.1f} s, {ahead:.2f} m 앞, {took:.2f} s, {ENDS[why]}")
    print(f"\n전역 지도 간격 p50 {min(r['gap'] for r in rows.values()):.2f} ~ {max(r['gap'] for r in rows.values()):.2f} s, "
          f"입력 늦음 최대 {max(r['late'] for r in rows.values()):.3f} s")


if __name__ == "__main__":
    main()
