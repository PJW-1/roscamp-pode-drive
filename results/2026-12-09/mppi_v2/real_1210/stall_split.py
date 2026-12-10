#!/usr/bin/env python3
"""12-10 실물 MPPI(A3f) 구간의 멈칫 나누기(12-02 실물 분석 rotshim_timeline.py와 같은 방식). 판정은 내지 않는다.

  source /opt/ros/jazzy/setup.bash
  python3 stall_split.py --root <실물 기록 폴더 results/2026-12-10/mppi_a3_real> --tag 1210_navfn_a3f_once \
      --launch robot/launch_200809.log --out DIR

구간 창 · shim 넘김 · 지나침은 실물 판 요약 도구 cell_summary.py(f285bdd0, 옆 사본)를 그대로 쓴다.
시각은 bag 수신 시각(로봇 시계). 명령 가르기(12-02): cmd_vel 바로 앞 15 ms 안에 compute_ms가 있으면 mppi,
아니고 v == 0, w != 0이면 rot(실물 Nav2에는 velocity smoother가 없어 v가 정확히 0인 회전은 RotationShim만 낸다,
RPP 구간에서는 RPP 자신의 제자리 회전), v == w == 0이면 zero, 나머지 other.
  (a) rot 조각(0.15 s 안 간격으로 이은 것): 시작 때 goal까지 XY_TOL 안이면 goal 방향, 아니고 시작 전 0.3 s 안에
      plan_kept 도착이 있으면 새 경로(구간 첫 경로면 첫, 아니면 중간), 나머지 그 밖. 각도는 그 경로 · 도착 + 0.05 s
      자세로 다시 잰 shim 각도(새 경로가 아니면 시작 때 최근 경로).
  (b) 후진: v < -REV_V 명령을 0.15 s 안 간격으로 이은 조각. 그때 카트 상자까지 발자국 거리(cell_summary 방식),
      scan 최소 거리(아무 물체, 벽 · 사용자 장애물 · 카트 포함)와 그 방향(몸 기준).
  (c) controller_server "Control loop missed its desired rate" 경고 시각, 그 초의 보드 CPU % · component_container
      프로세스 CPU %(CPU 기록 시각 0 = 녹화기 "Recording..." + CPU_LAG_S, 추정 ±2 s: 두 판 모두 container 첫 CPU 줄과 첫 launch 줄 사이가 10.3 · 10.4 s로 같음), 앞뒤 0.5 s 최대 compute_ms.
  MPPI 운전 중 머리 방향 차이: mppi 명령(v >= 0.05, goal 0.15 m 밖)마다 최근 plan_kept와 명령 시각 자세로 잰
      shim 각도의 크기 비율(> 0.25, > 0.39, > 0.5, > 0.785).
"""
from __future__ import annotations

import argparse
import bisect
import collections
import csv
import json
import math
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import cell_summary_f285bdd0 as cs  # noqa: E402

NS = "/pode2"
CTL = "FollowPathMPPI_G_settle_A3_e_f"
MPPI_LAG = 0.015
NEW_PATH_S = 0.3
REV_V = 0.005
DRIVE_V = 0.05
GOAL_FAR = 0.15
CPU_LAG_S = 1.0
BINS = (0.25, 0.39, 0.5, 0.785)
MISSED = re.compile(r"\[WARN\] \[(\d+\.\d+)\] \[[^\]]*controller_server\]: Control loop missed its desired rate")
RECORDING = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[rosbag2_recorder\]: Recording\.\.\.")


# ---- 명령 가르기 ----
def label_cmds(cmd: list, ct: list) -> list[str]:
    out = []
    for t, v, w in cmd:
        i = bisect.bisect_right(ct, t) - 1
        if i >= 0 and t - ct[i] <= MPPI_LAG:
            out.append("mppi")
        elif v == 0.0 and w != 0.0:
            out.append("rot")
        elif v == 0.0 and w == 0.0:
            out.append("zero")
        else:
            out.append("other")
    return out


def pieces(cmd: list, ok) -> list[tuple[int, int]]:
    """ok(i)가 참인 명령을 cs.JOIN 안 간격으로 이은 [i, j] 조각."""
    out, i = [], 0
    while i < len(cmd):
        if not ok(i):
            i += 1
            continue
        j = i
        while j + 1 < len(cmd) and ok(j + 1) and cmd[j + 1][0] - cmd[j][0] < cs.JOIN:
            j += 1
        out.append((i, j))
        i = j + 1
    return out


def leg_pieces(cmd: list, ok, t0: float, t1: float) -> list[tuple[int, int]]:
    """구간 창 [t0, t1] 안 명령만으로 만든 조각(창 밖 명령은 잇지도 세지도 않음)."""
    return pieces(cmd, lambda k: t0 <= cmd[k][0] <= t1 and ok(k))


def busy_at(ta: float, spans: list) -> bool:
    """ta가 어느 회전 조각의 첫 명령 ~ 마지막 명령 사이(양 끝 포함)에 있으면 참."""
    return any(a <= ta <= b for a, b in spans)


def trig_after(ta: float, starts: list) -> bool:
    """ta 뒤(같은 시각 포함) NEW_PATH_S 안에 회전 조각이 시작했으면 참. starts는 정렬된 시작 시각."""
    u = bisect.bisect_left(starts, ta)
    return u < len(starts) and starts[u] - ta <= NEW_PATH_S + 1e-9


def handoff_pieces(cmd: list) -> list[tuple[float, tuple[int, int]]]:
    """cs.find_handoffs와 같은 규칙으로 (넘김 시각, 그 넘김을 만든 회전 조각 (i, j)). 짝은 인덱스로 정한다."""
    ps = cs.rot_pieces(cmd)
    out = []
    for p, (i, j) in enumerate(ps):
        k = next((q for q in range(j + 1, len(cmd)) if cmd[q][1] != 0.0), None)
        if k is None or (p + 1 < len(ps) and ps[p + 1][0] < k):
            continue
        out.append((cmd[k][0], (i, j)))
    return out


def rot_class(t: float, goal_d: float, arrivals: list, first_t: float) -> tuple[str, float | None]:
    """(분류, 그 경로 도착 시각). arrivals는 정렬된 plan_kept 시각."""
    if goal_d <= cs.XY_TOL:
        return "goal 방향", None
    i = bisect.bisect_right(arrivals, t) - 1
    if i >= 0 and t - arrivals[i] <= NEW_PATH_S:
        return ("새 경로(첫)" if abs(arrivals[i] - first_t) < 1e-9 else "새 경로(중간)"), arrivals[i]
    return "그 밖", None


def heading_ratio(angles: list) -> dict:
    a = [abs(x) for x in angles]
    return {"n": len(a), **{f">{b}": (sum(x > b for x in a) / len(a) if a else None) for b in BINS},
            "p50": statistics.median(a) if a else None}


def near_angle(path: list, pose: tuple, ahead: float = cs.SAMPLE) -> float:
    """참고 정의(판정 밖): 로봇에 가장 가까운 경로 점에서 경로를 따라 ahead 앞 점까지의 각도."""
    i = min(range(len(path)), key=lambda k: math.hypot(path[k][0] - pose[0], path[k][1] - pose[1]))
    acc, pt = 0.0, path[-1]
    for a, b in zip(path[i:], path[i + 1:]):
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        if acc >= ahead:
            pt = b
            break
    dx, dy = pt[0] - pose[0], pt[1] - pose[1]
    c, s_ = math.cos(pose[2]), math.sin(pose[2])
    return math.atan2(-s_ * dx + c * dy, c * dx + s_ * dy)


def sample_point(path: list) -> tuple:
    """cs.shim_angle이 쓰는 표본점(경로 첫 점에서 SAMPLE 이상 떨어진 첫 점)."""
    start = path[0]
    return next((p for p in path[1:] if math.hypot(p[0] - start[0], p[1] - start[1]) >= cs.SAMPLE), path[-1])


def probe(th: float, kept: list, kt: list, P) -> dict:
    """넘김 창(cs.GRID_*) 격자에서 판정 정의의 지나침이 가장 큰 때 표본점까지 거리와, 참고 정의의 지나침."""
    e, en, dist = [], [], []
    for k in range(cs.GRID_N):
        t = th + k * cs.GRID_DT
        path = kept[bisect.bisect_right(kt, t) - 1][1]
        pose = P.map_pose(t)
        e.append(cs.shim_angle(path, pose))
        en.append(near_angle(path, pose))
        sp = sample_point(path)
        dist.append(math.hypot(sp[0] - pose[0], sp[1] - pose[1]))
    s0 = cs.sign(e[0])
    opp = [k for k in range(len(e)) if s0 and cs.sign(e[k]) == -s0]
    kmax = max(opp, key=lambda k: abs(e[k])) if opp else None
    return {"near_ov": cs.overshoot_size(en), "sample_dist_at_max": None if kmax is None else dist[kmax]}


# ---- 로그 ----
def missed_times(launch: Path) -> list[float]:
    out = []
    for line in launch.read_text(errors="replace").splitlines():
        m = MISSED.search(line)
        if m:
            out.append(float(m.group(1)))
    return out


def recording_t(bag_log: Path) -> float | None:
    for line in bag_log.read_text(errors="replace").splitlines():
        m = RECORDING.search(line)
        if m:
            return float(m.group(1))
    return None


def read_cpu(path: Path) -> dict:
    """t_s(정수 초) → {"board": %, "container": % 합}."""
    out: dict = collections.defaultdict(lambda: {"board": None, "container": 0.0})
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            k = int(round(float(r["t_s"])))
            if r["kind"] == "board":
                out[k]["board"] = float(r["cpu_pct"])
            elif r["kind"] == "proc" and r["name"].startswith("component_conta"):
                out[k]["container"] += float(r["cpu_pct"])
    return out


def cpu_at(cpu: dict, t0: float | None, t: float) -> tuple:
    if t0 is None:
        return None, None
    c = cpu.get(int(round(t - t0)))
    return (None, None) if c is None else (c["board"], c["container"])


# ---- scan ----
def scan_min(scans: list, st: list, t: float) -> tuple:
    """t에 가장 가까운 scan(0.2 s 안)의 최소 거리(m)와 몸 기준 방향(도, 라이다 틀)."""
    i = bisect.bisect_left(st, t)
    best = min((k for k in (i - 1, i) if 0 <= k < len(scans)), key=lambda k: abs(st[k] - t), default=None)
    if best is None or abs(st[best] - t) > 0.2:
        return None, None
    m = scans[best][1]
    rs = [(r, m.angle_min + k * m.angle_increment) for k, r in enumerate(m.ranges)
          if math.isfinite(r) and m.range_min <= r <= m.range_max]
    if not rs:
        return None, None
    r, a = min(rs)
    return r, math.degrees(cs._wrap(a))


# ---- 한 판 ----
def parse_exclude(items: list[str]) -> dict[str, set[str]]:
    """["TAG:9,10", ...] → {TAG: {"9", "10"}}: 판정에서 뺀 구간(legs CSV idx). 형식이 틀리면 ValueError."""
    out: dict[str, set[str]] = {}
    for it in items:
        tag, sep, ids = it.partition(":")
        parts = [x.strip() for x in ids.split(",")]
        if not sep or not tag.strip() or not parts or any(not x.isdigit() for x in parts):
            raise ValueError(f"--exclude 형식은 TAG:IDX[,IDX...](IDX는 0 이상 정수): {it!r}")
        out.setdefault(tag.strip(), set()).update(str(int(x)) for x in parts)
    return out


def check_skip(tag: str, skip: set, idxs: list) -> None:
    """뺄 구간이 그 판의 legs CSV idx에 모두 있어야 한다."""
    unknown = set(skip) - set(idxs)
    if unknown:
        raise ValueError(f"{tag}: legs CSV에 없는 구간 {sorted(unknown, key=int)}")


def analyse(root: Path, tag: str, launch: Path, ns: str = NS, ctl: str = CTL, skip: set = frozenset()) -> dict:
    T = {k: f"{ns}/{k}" for k in ("odom", "tf", "cmd_vel", "plan_kept", "scan", f"{ctl}/compute_ms",
                                  "navigate_to_pose/_action/status")}
    data, have = cs.read_bag(root / "robot" / tag, set(T.values()))
    status = [(t, [(bytes(s.goal_info.goal_id.uuid), s.status) for s in m.status_list])
              for t, m in data[T["navigate_to_pose/_action/status"]]]
    pairs = cs.map_legs(cs.goal_windows(status), cs.read_legs(root / "runs" / f"legs_{tag}.csv"))
    check_skip(tag, skip, [r["idx"] for r, _ in pairs])
    P = cs.Poses(data[T["odom"]], data[T["tf"]])
    cmd = [(t, m.linear.x, m.angular.z) for t, m in data[T["cmd_vel"]]]
    ct = [t for t, _ in data[T[f"{ctl}/compute_ms"]]]
    cms = [(t, m.data) for t, m in data[T[f"{ctl}/compute_ms"]]]
    lab = label_cmds(cmd, ct)
    kept = [(t, [(p.pose.position.x, p.pose.position.y) for p in m.poses]) for t, m in data[T["plan_kept"]]]
    kt = [t for t, _ in kept]
    scans = data[T["scan"]]
    sct = [t for t, _ in scans]
    miss = missed_times(launch)
    rec_t = recording_t(root / "robot" / f"bag_{tag}.log")
    cpu_t0 = None if rec_t is None else rec_t + CPU_LAG_S
    cpu = read_cpu(root / "robot" / f"cpu_{tag}.csv")
    hand = cs.find_handoffs(cmd)
    hand_p = handoff_pieces(cmd)
    cmd_t = [c[0] for c in cmd]
    t_last = min(cmd[-1][0], P.ot[-1])
    legs = []
    for r, g in pairs:
        if r["kind"] not in cs.JUDGED or not g["ok"] or g["t1"] is None or r["idx"] in skip:
            continue
        t0, t1 = g["t0"], g["t1"]
        goal = cs.PTS[r["to"]]
        idx = [i for i, c in enumerate(cmd) if t0 <= c[0] <= t1]
        lo = {"tag": tag, "idx": r["idx"], "cell": r["cell"], "kind": r["kind"], "leg": f"{r['from']}→{r['to']}",
              "ctl": r["ctl"], "t0": t0, "t1": t1, "dur_s": t1 - t0,
              "cmd": dict(collections.Counter(lab[i] for i in idx))}
        arr = [t for t in kt if t0 <= t <= t1]
        first = arr[0] if arr else t0
        # (a) 제자리 회전 조각
        rots = []
        rot_leg = leg_pieces(cmd, lambda k: lab[k] == "rot", t0, t1)
        for i, j in rot_leg:
            pose = P.map_pose(cmd[i][0])
            gd = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
            cls, at = rot_class(cmd[i][0], gd, arr, first)
            q = bisect.bisect_right(kt, at if at is not None else cmd[i][0]) - 1
            ang = None
            if q >= 0 and len(kept[q][1]) >= 2:
                ang = cs.shim_angle(kept[q][1], P.map_pose((at if at is not None else cmd[i][0]) + 0.05))
            turned = P._interp(cmd[j][0] + cs.JOIN, P.oyaw) - P._interp(cmd[i][0], P.oyaw)
            sm = scan_min(scans, sct, cmd[i][0])
            rots.append({"t_abs": cmd[i][0], "t_end": cmd[j][0], "t": cmd[i][0] - t0, "dur": cmd[j][0] - cmd[i][0] + 0.05, "cls": cls,
                         "angle": ang, "turned": turned, "goal_d": gd, "pose": list(pose),
                         "cart_m": cs.poly_rect_dist(cs.place(cs.FOOTPRINT, pose)),
                         "scan_min_m": sm[0], "scan_dir_deg": sm[1]})
        lo["rot"] = rots
        # 새 경로가 올 때마다 shim 각도(구간 첫 경로 · goal XY_TOL 안 뺌). busy = 그때 이미 회전 중
        starts = [cmd[i][0] for i, _ in rot_leg]
        spans = [(cmd[i][0], cmd[j][0]) for i, j in rot_leg]
        arrs = []
        for ta in arr[1:]:
            pose = P.map_pose(ta + 0.05)
            q = bisect.bisect_right(kt, ta) - 1
            if math.hypot(goal[0] - pose[0], goal[1] - pose[1]) <= cs.XY_TOL or len(kept[q][1]) < 2:
                continue
            busy, trig = busy_at(ta, spans), trig_after(ta, starts)
            arrs.append({"t": ta - t0, "angle": cs.shim_angle(kept[q][1], pose), "busy": busy, "trig": trig})
        lo["arrivals"] = arrs
        lo["arrival_gaps"] = [b - a for a, b in zip(arr, arr[1:])]
        # (b) 후진
        revs = []
        for i, j in leg_pieces(cmd, lambda k: cmd[k][1] < -REV_V, t0, t1):
            ts = [cmd[k][0] for k in range(i, j + 1)]
            dmin = min(cs.poly_rect_dist(cs.place(cs.FOOTPRINT, P.map_pose(t))) for t in ts)
            sm = [scan_min(scans, sct, t) for t in ts]
            sm = [x for x in sm if x[0] is not None]
            near = min(sm) if sm else (None, None)
            revs.append({"t": cmd[i][0] - t0, "dur": cmd[j][0] - cmd[i][0] + 0.05,
                         "v_min": min(cmd[k][1] for k in range(i, j + 1)),
                         "labels": dict(collections.Counter(lab[k] for k in range(i, j + 1))),
                         "cart_m": dmin, "scan_min_m": near[0], "scan_dir_deg": near[1]})
        lo["rev"] = revs
        lo["neg_v_cmds"] = sum(1 for i in idx if cmd[i][1] < 0.0)
        # (c) 주기 놓침
        ms = []
        for tm in miss:
            if not (t0 <= tm <= t1):
                continue
            b, c = cpu_at(cpu, cpu_t0, tm)
            near_ms = [v for t, v in cms if abs(t - tm) <= 0.5]
            ms.append({"t": tm - t0, "board_cpu": b, "container_cpu": c,
                       "compute_ms_max": max(near_ms) if near_ms else None})
        lo["missed"] = ms
        boards = [cpu[k]["board"] for k in cpu if cpu_t0 is not None and t0 <= cpu_t0 + k <= t1
                  and cpu[k]["board"] is not None]
        lo["board_cpu_p50"] = statistics.median(boards) if boards else None
        # MPPI 운전 중 머리 방향 차이
        angs, near = [], []
        for i in idx:
            if lab[i] != "mppi" or cmd[i][1] < DRIVE_V:
                continue
            pose = P.map_pose(cmd[i][0])
            if math.hypot(goal[0] - pose[0], goal[1] - pose[1]) < GOAL_FAR:
                continue
            q = bisect.bisect_right(kt, cmd[i][0]) - 1
            if q >= 0 and len(kept[q][1]) >= 2:
                angs.append(cs.shim_angle(kept[q][1], pose))
                near.append(near_angle(kept[q][1], pose))
        lo["heading"] = heading_ratio(angs)
        lo["heading_angles"] = angs
        lo["heading_near_angles"] = near
        # 넘김 뒤 지나침(cell_summary 그대로)
        def cover(a, b):
            return cs.gap_reason(P.ot, a, b, cs.ODOM_GAP_S) or cs.gap_reason(P.mt, a, b, cs.MAP_GAP_S)
        lo["overshoot"] = cs.leg_overshoots(hand, t0, t1, t_last, kept, P, cmd_t, cover)
        # 넘김마다 지나침과 그 앞 회전 조각의 분류
        byc = []
        for th, (i, j) in hand_p:
            v = cs.leg_overshoots([th], t0, t1, t_last, kept, P, cmd_t, cover)
            if not v:
                continue
            if cmd[i][0] < t0:
                cls = "구간 앞 회전"
            elif not any(lab[k] == "rot" for k in range(i, j + 1)):
                cls = "MPPI v = 0 회전"
            else:
                ps = P.map_pose(cmd[i][0])
                cls = rot_class(cmd[i][0], math.hypot(goal[0] - ps[0], goal[1] - ps[1]), arr, first)[0]
            byc.append({"t": th - t0, "cls": cls, "ov": v[0], **probe(th, kept, kt, P)})
        lo["overshoot_by"] = byc
        lo["turn_s"] = cs.turn_s([cmd[i] for i in idx], t0, t1)
        legs.append(lo)
    return {"tag": tag, "ctl": ctl, "skipped": sorted(skip, key=int), "launch": str(launch), "missed_total": len(miss), "cpu_t0": cpu_t0,
            "missing": sorted(v for v in T.values() if v not in have), "legs": legs}


# ---- 표 ----
def f(v, n=2):
    return "-" if v is None else f"{v:.{n}f}"


def leg_row(lo: dict) -> str:
    rots = lo["rot"]
    by = collections.defaultdict(lambda: [0, 0.0])
    for x in rots:
        by[x["cls"]][0] += 1
        by[x["cls"]][1] += x["dur"]
    rot_s = " · ".join(f"{k} {n}번 {s:.1f} s" for k, (n, s) in sorted(by.items())) or "0"
    mid = [x for x in rots if x["cls"] == "새 경로(중간)" and x["angle"] is not None]
    mid_ang = f"{statistics.median(abs(x['angle']) for x in mid):.2f}" if mid else "-"
    rev = lo["rev"]
    rev_s = (f"{len(rev)}번 {sum(x['dur'] for x in rev):.1f} s, 카트 {f(min(x['cart_m'] for x in rev), 3)} m, "
             f"scan 최소 {f(min((x['scan_min_m'] for x in rev if x['scan_min_m'] is not None), default=None), 3)} m"
             if rev else "0")
    ms = lo["missed"]
    ms_s = (f"{len(ms)}번, 보드 CPU {f(statistics.median([x['board_cpu'] for x in ms if x['board_cpu'] is not None]) if any(x['board_cpu'] is not None for x in ms) else None, 0)} %"
            if ms else "0")
    h = lo["heading"]
    ov = lo["overshoot"]
    ov_s = f"{math.degrees(statistics.fmean(ov)):.1f}° ({len(ov)})" if ov else "-"
    hr = "-" if not h["n"] else f"{100 * h['>0.25']:.0f} % ({h['n']})"
    return (f"| {lo['tag']} | {lo['ctl'].replace('FollowPathMPPI_G_settle_', '')} | "
            f"{lo['kind']} | {lo['leg']} | {lo['dur_s']:.1f} | {lo['turn_s']:.1f} | {rot_s} | {mid_ang} | {rev_s} | "
            f"{ms_s} (판 보드 CPU 가운데 {f(lo['board_cpu_p50'], 0)} %) | {hr} | {ov_s} |")


HEAD = ["| 판 | controller | 장면 | 구간 | 걸린 s | turn_s | (a) 제자리 회전 조각 | 중간 경로 회전 각도 가운데 rad | "
        "(b) 후진 | (c) 주기 놓침 | MPPI 운전 중 머리 차이 > 0.25 | 넘김 뒤 지나침 평균 (잰 수) |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|"]


def groups(runs: list[dict], ctl_prefix: str):
    """(controller, 장면, 구간들): controller 이름 차례, 장면은 cs.JUDGED 차례."""
    ctls = sorted({lo["ctl"] for r in runs for lo in r["legs"] if lo["ctl"].startswith(ctl_prefix)})
    for c in ctls:
        for kind in cs.JUDGED:
            L = [lo for r in runs for lo in r["legs"] if lo["kind"] == kind and lo["ctl"] == c]
            if L:
                yield c.replace("FollowPathMPPI_G_settle_", ""), kind, L


def scene_rows(runs: list[dict], ctl_prefix: str) -> list[str]:
    out = ["| controller | 장면 | 구간 수 | (a) 새 경로(중간) 회전 번/구간 · s/구간 | (a) 새 경로(첫) s/구간 | (a) goal 방향 s/구간 | "
           "(b) 후진 번/구간 · s/구간 (v < 0 명령 수) | (c) 주기 놓침 번/구간 | 머리 차이 > 0.25 / > 0.39 / > 0.5 / > 0.785 (명령 수) | "
           "참고 정의 머리 차이 > 0.25 / > 0.39 / > 0.5 / > 0.785 | 지나침 평균 (잰 수) | 참고 정의 지나침 평균 |",
           "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for ctl, kind, L in groups(runs, ctl_prefix):
        n = len(L)

        def cls(c):
            xs = [x for lo in L for x in lo["rot"] if x["cls"] == c]
            return len(xs) / n, sum(x["dur"] for x in xs) / n
        mid, fst, gol = cls("새 경로(중간)"), cls("새 경로(첫)"), cls("goal 방향")
        rv = [x for lo in L for x in lo["rev"]]
        ms = [x for lo in L for x in lo["missed"]]
        h = heading_ratio([a for lo in L for a in lo["heading_angles"]])
        ov = [v for lo in L for v in lo["overshoot"]]
        ovn = [o["near_ov"] for lo in L for o in lo["overshoot_by"]]
        hs = "-" if not h["n"] else " / ".join(f"{100 * h[f'>{b}']:.0f} %" for b in BINS) + f" ({h['n']})"
        hn = heading_ratio([a for lo in L for a in lo["heading_near_angles"]])
        hns = "-" if not hn["n"] else " / ".join(f"{100 * hn[f'>{b}']:.0f} %" for b in BINS)
        out.append(f"| {ctl} | {kind} | {n} | {mid[0]:.1f} · {mid[1]:.2f} | {fst[1]:.2f} | {gol[1]:.2f} | "
                   f"{len(rv) / n:.1f} · {sum(x['dur'] for x in rv) / n:.2f} ({sum(lo['neg_v_cmds'] for lo in L)}) | {len(ms) / n:.1f} | {hs} | {hns} | "
                   f"{(f'{math.degrees(statistics.fmean(ov)):.1f}° ({len(ov)})') if ov else '-'} | "
                   f"{(f'{math.degrees(statistics.fmean(ovn)):.1f}°') if ovn else '-'} |")
    return out


def arrival_rows(runs: list[dict], ctl_prefix: str) -> list[str]:
    out = ["| controller | 장면 | 구간 수 | 새 경로 도착(첫 · goal 근처 뺌) | 그때 이미 회전 중 | 회전 중 아님: \\|각도\\| > 0.25 | "
           "그 가운데 0.3 s 안 회전 시작 | \\|각도\\| ≤ 0.25인데 회전 시작 | \\|각도\\| > 0.5 | 0.25 < \\|각도\\| ≤ 0.5 | "
           "지나침 평균: 첫 경로 회전 뒤 / 중간 경로 회전 뒤 / goal 방향 회전 뒤 (잰 수) | "
           "경로 도착 간격 가운데 s |", "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for ctl, kind, L in groups(runs, ctl_prefix):
        A = [a for lo in L for a in lo["arrivals"]]
        free = [a for a in A if not a["busy"]]
        big = [a for a in free if abs(a["angle"]) > 0.25]
        ob = [o for lo in L for o in lo["overshoot_by"]]

        def ovs(c):
            v = [o["ov"] for o in ob if o["cls"] == c]
            return f"{math.degrees(statistics.fmean(v)):.1f}° ({len(v)})" if v else "- (0)"
        out.append(f"| {ctl} | {kind} | {len(L)} | {len(A)} | {len(A) - len(free)} | {len(big)} | "
                   f"{sum(a['trig'] for a in big)} | {sum(a['trig'] for a in free if abs(a['angle']) <= 0.25)} | "
                   f"{sum(abs(a['angle']) > 0.5 for a in free)} | {sum(0.25 < abs(a['angle']) <= 0.5 for a in free)} | "
                   f"{ovs('새 경로(첫)')} / {ovs('새 경로(중간)')} / {ovs('goal 방향')} | "
                   f"{statistics.median([g for lo in L for g in lo['arrival_gaps']]):.2f} |")
    return out


def overshoot_rows(runs: list[dict]) -> list[str]:
    out = ["| 판 | controller | 장면 | 구간 | 넘김 시각 s | 앞 회전 | 지나침(판정 정의) | 가장 클 때 표본점까지 m | "
           "참고: 로봇 기준 정의 지나침 |", "|---|---|---|---|---|---|---|---|---|"]
    for r in runs:
        for lo in r["legs"]:
            for o in lo["overshoot_by"]:
                out.append(f"| {r['tag']} | {lo['ctl'].replace('FollowPathMPPI_G_settle_', '')} | "
                           f"{lo['kind']} | {lo['leg']} | {o['t']:.1f} | {o['cls']} | {math.degrees(o['ov']):.1f}° | "
                           f"{f(o['sample_dist_at_max'], 3)} | {math.degrees(o['near_ov']):.1f}° |")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--run", nargs="+", action="append", required=True,
                    help="TAG LAUNCH [CTL]: 판 TAG, 그 판의 robot/launch_*.log(root 기준), MPPI controller 이름(기본 A3f)")
    ap.add_argument("--exclude", action="append", default=[],
                    help="TAG:IDX,IDX: 판정에서 뺀 구간(legs CSV idx), 여러 번 줄 수 있음")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    if any(len(x) not in (2, 3) for x in a.run):
        ap.error("--run은 TAG LAUNCH [CTL]")
    try:
        ex = parse_exclude(a.exclude)
    except ValueError as e:
        ap.error(str(e))
    if set(ex) - {x[0] for x in a.run}:
        ap.error(f"--exclude의 TAG가 --run에 없다: {sorted(set(ex) - {x[0] for x in a.run})}")
    runs = [analyse(a.root, x[0], a.root / x[1], ctl=x[2] if len(x) == 3 else CTL, skip=ex.get(x[0], frozenset()))
            for x in a.run]
    L = ["# 실물 MPPI 멈칫 나누기 (stall_split.py, 12-02 실물 분석 방식)", ""]
    for r in runs:
        L.append(f"- {r['tag']} ({r['ctl']}): launch {Path(r['launch']).name}, 주기 놓침 경고 전체 {r['missed_total']}번, "
                 f"CPU 시각 0 = {f(r['cpu_t0'], 1)}(녹화기 Recording + {CPU_LAG_S} s, 추정)"
                 + (f", 뺀 구간 {','.join(r['skipped'])}" if r["skipped"] else "")
                 + (f", bag에 없는 토픽 {r['missing']}" if r["missing"] else ""))
    L += ["", "## 장면별 (MPPI 구간)", "", *scene_rows(runs, "FollowPathMPPI"), "",
          "## 장면별 (RPP 구간, 견줌)", "", *scene_rows(runs, "FollowPathGoal"), "",
          "## 새 경로가 올 때 shim 각도와 넘김 뒤 지나침 (MPPI 구간)", "", *arrival_rows(runs, "FollowPathMPPI"), "",
          "## 넘김마다 지나침 (판정 정의와 참고 정의)", "", *overshoot_rows(runs), "", "## 구간별", "", *HEAD]
    L += [leg_row(lo) for r in runs for lo in r["legs"]]
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "stall_split.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    slim = [{**r, "legs": [{k: v for k, v in lo.items() if k not in ("heading_angles", "heading_near_angles")} for lo in r["legs"]]} for r in runs]
    (a.out / "stall_split.json").write_text(json.dumps(slim, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
