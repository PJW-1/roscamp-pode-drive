"""C1: G4 여섯째 run1에서 pode2가 W에서 O_IN으로 못 떠난 까닭을 기록에서 모은다(기록 전용, ROS 없음).

읽는 것: data/<판>/{events,robots,zones,releases,recovery_probe}.csv, launch_no_bridge.log(WSL 판 폴더 launch.log에서
gz_bridge 줄만 뺀 사본). 쓰는 것: data/c1_window.md(195 ~ 230 s 창), data/c1_w_departures.md(세 판의 W 떠남 표).
쓰기: python c1_window.py
"""
from __future__ import annotations

import csv
import math
import re
import bisect
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(REPO / "pc" / "fleet_core"))
from fleet_core.fleet_map.fleet_map import load_fleet_map  # noqa: E402
from fleet_core.fleet_map.keepout import dock_openings, mask  # noqa: E402

RUNS = {"a4_run1": "넷째 run1", "a6_run1": "여섯째 run1", "a6_run2": "여섯째 run2"}
LINE = re.compile(r"^\[([^\]]+)\] \[(\w+)\] \[(\d+\.\d+)\] \[([^\]]+)\]: (.*)$")
MASK_RES, MAP_ORIGIN, MAP_PAD = 0.01, (-0.15, -0.15), 0.15  # arena_maps FINE_M, map_origin, MAP_PAD_M


def load(run):
    d = HERE / "data" / run
    events = [(float(r[0]), r[1], r[2], r[3], r[4])
              for r in list(csv.reader(open(d / "events.csv", encoding="utf-8")))[1:]]
    robots = [(float(r["time_s"]), r["robot"], float(r["x"]), float(r["y"]), r["state"])
              for r in csv.DictReader(open(d / "robots.csv", encoding="utf-8"))]
    zones = [(float(r["time_s"]), r["zone"], r["old_holder"], r["new_holder"])
             for r in csv.DictReader(open(d / "zones.csv", encoding="utf-8"))]
    log = [m.groups() for m in (LINE.match(s.rstrip("\n"))
                                for s in open(d / "launch_no_bridge.log", encoding="utf-8")) if m]
    # 벽시계 -> Gazebo 시각: 같은 글의 fleet_manager 줄과 events.csv 줄을 차례대로 짝짓고, 줄마다 벽시계로 가장 가까운
    # 짝의 차이를 쓴다(Gazebo가 실시간보다 느린 판에서는 차이가 판 안에서 바뀐다)
    queue = {}
    for t, _, _, code, detail in events:
        queue.setdefault(f"{code} {detail}", []).append(t)
    pairs = []
    for _, _, w, node, msg in log:
        if node == "fleet_manager" and queue.get(msg):
            pairs.append((float(w), float(w) - queue[msg].pop(0)))
    walls = [p[0] for p in pairs]

    def offset_at(w):
        i = bisect.bisect_left(walls, w)
        near = [j for j in (i - 1, i) if 0 <= j < len(pairs)]
        return pairs[min(near, key=lambda j: abs(walls[j] - w))][1]
    spread = (min(p[1] for p in pairs), max(p[1] for p in pairs))
    log = [(float(w) - offset_at(float(w)), proc, lvl, node, msg) for proc, lvl, w, node, msg in log]
    return events, robots, zones, log, spread, len(pairs)


def pose_at(robots, robot, t):
    rows = [r for r in robots if r[1] == robot and r[0] <= t]
    return rows[-1] if rows else None


def keepout_grid(site):
    nx = math.ceil(round((site.bounds()[2] + 2 * MAP_PAD) / MASK_RES, 6))
    ny = math.ceil(round((site.bounds()[3] + 2 * MAP_PAD) / MASK_RES, 6))
    g = mask(site, nx, ny, MASK_RES, MAP_ORIGIN)
    return lambda x, y: g[math.floor((y - MAP_ORIGIN[1]) / MASK_RES)][math.floor((x - MAP_ORIGIN[0]) / MASK_RES)]


def window(site, run="a6_run1", t0=195.0, t1=230.0):
    events, robots, zones, log, spread, n = load(run)
    out = [f"# C1 창: {RUNS[run]} {t0:.0f} ~ {t1:.0f} s", "",
           f"벽시계 → Gazebo 시각: fleet_manager 줄 {n}개를 events.csv와 차례대로 짝지어, 줄마다 가장 가까운 짝의 차이를 썼다"
           f" (차이 범위 {spread[0]:.3f} ~ {spread[1]:.3f} s).", "",
           "## 로봇 자리(robots.csv, AMCL 보고 자리, 약 2.4 s마다)", "",
           "| t s | pode1 x, y, 상태 | pode2 | pode3 |", "|---|---|---|---|"]
    t = t0
    while t <= t1:
        cells = []
        for robot in ("pode1", "pode2", "pode3"):
            p = pose_at(robots, robot, t)
            cells.append(f"{p[2]:.3f}, {p[3]:.3f}, {p[4]}" if p else "-")
        out.append(f"| {t:.1f} | " + " | ".join(cells) + " |")
        t += 2.4
    held = {}
    for tz, zone, _, new in zones:
        if tz <= t0:
            held[zone] = new
    out += ["", f"## 구역을 쥔 로봇({t0:.0f} s 때와 그 뒤 바뀜, zones.csv)", "",
            "- " + ", ".join(f"{z}: {h or '없음'}" for z, h in sorted(held.items()))]
    out += [f"- {tz:.3f} {zone}: {old or '없음'} -> {new or '없음'}" for tz, zone, old, new in zones if t0 < tz <= t1]
    out += ["", "## 사건(events.csv)", ""]
    out += [f"- {te:.3f} {who} {code} {detail}" for te, _, who, code, detail in events if t0 <= te <= t1]
    keep = ("planner_server", "pode2.pode_fsm", "pode3.pode_fsm", "pode1.pode_fsm", "recovery_probe",
            "sim_stand_in", "bt_navigator", "KeepoutFilter")
    out += ["", "## launch.log 줄(planner, pode_fsm, recovery_probe, 대역, keepout 필터; Gazebo 시각으로 고침)", ""]
    out += [f"- {tl:.3f} [{node}] {msg}" for tl, _, _, node, msg in log
            if t0 <= tl <= t1 and (any(k in node for k in keep) or "KeepoutFilter" in msg)
            and "fleet_manager" not in node]
    # 보고된 장애물 점 (1.95, 0.39)이 무엇인지: 로봇 자리에서 방향으로 곧게 본 동쪽 벽
    x, y, yaw = 1.8351, 0.4146, -0.1530  # recovery_probe 202.392 s amcl
    d = (site.bounds()[2] - x) / math.cos(yaw)
    out += ["", "## 보고된 장애물 점 확인", "",
            f"- 로봇 AMCL ({x}, {y}, {math.degrees(yaw):.1f}°)에서 보는 방향으로 곧게 가면 동쪽 벽 x {site.bounds()[2]}에 "
            f"{d:.3f} m 뒤 ({site.bounds()[2]:.3f}, {y + d * math.sin(yaw):.3f})에 닿는다. 점 (1.95, 0.39)은 벽에서 "
            f"{site.bounds()[2] - 1.95:.3f} m, 로봇에서 {math.dist((x, y), (1.95, 0.39)):.3f} m이다."]
    (HERE / "data" / "c1_window.md").write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")


def departures(site):
    inside = keepout_grid(site)
    opening = next(r for zid, r in dock_openings(site) if zid == site.zones["WORK_DOCK"].id)
    out = ["# W에서 떠나는 지시(세 판). 자리는 지시 직전 robots.csv(AMCL), keepout은 1 cm 마스크(arena_maps FINE_M)",
           "",
           f"WORK_DOCK keepout 열린 상자(dock_openings): x {opening[0]:.3f} ~ {opening[2]:.3f}, "
           f"y {opening[1]:.3f} ~ {opening[3]:.3f}. W 노드 {site.node_pose('W')}, W_F {site.node_pose('W_F')}.",
           "",
           "| 판 | t s | 로봇 | 지시 | 도킹 보고 | 자리 x, y | 1 cm 마스크에서 keepout | 열린 상자 아래 m | "
           "15 s 안 planner 실패(그때 출발 자리) | 다음 사건 |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for run in RUNS:
        events, robots, _, log, _, _ = load(run)
        last = {}
        for i, (t, _, who, code, detail) in enumerate(events):
            if code == "DOCKED" and "WORK" in detail:
                last[who] = detail
                continue
            if code != "ORDER_SENT" or who not in last:
                continue
            p = pose_at(robots, who, t)
            fails = [re.search(r"from \(([^)]*)\)", msg).group(1) for tl, _, _, node, msg in log
                     if node == f"{who}.planner_server" and "failed to plan" in msg and t - 1 <= tl <= t + 15]
            nxt = next((f"{te:.1f} {c} {dd}" for te, _, w2, c, dd in events[i + 1:]
                        if w2 == who and c in ("SEGMENT_DONE", "BLOCKED_WAIT")), "-")
            out.append(f"| {RUNS[run]} | {t:.1f} | {who} | {detail.split(':')[1].split(',')[0].strip()} "
                       f"| {last[who].replace('at WORK: ', '')} | {p[2]:.4f}, {p[3]:.4f} | "
                       f"{'예' if inside(p[2], p[3]) else '아니오'} | {opening[1] - p[3]:.3f} | "
                       f"{len(fails)}{' (' + ', '.join(sorted(set(fails))) + ')' if fails else ''} | {nxt} |")
            del last[who]
    (HERE / "data" / "c1_w_departures.md").write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")
    print("\n".join(out))


def main():
    site = load_fleet_map("v7")
    window(site)
    departures(site)


if __name__ == "__main__":
    main()
