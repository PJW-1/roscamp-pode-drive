#!/usr/bin/env python3
"""MPPI 장애물 옆 감속 원인 분석(criteria.md 정의 그대로). bag 폴더 여럿을 받아 합쳐 판정한다.
  source /opt/ros/jazzy/setup.bash
  python3 slowdown_cause.py <bag 폴더> [<bag 폴더> ...] [--out 폴더] [--ns /pode2]
시각마다(cmd_vel 표본) 셈:
  (1) 몸 직사각형(0.12 × 0.112 m, 로봇 자세 기준) 아래 칸 최대 비용
  (2) 명령 (vx, wz)을 time_steps × model_dt 굴린 근사 궤적 점(2걸음마다)의 비용 단계 비율
      (MPPI가 실제로 고른 궤적이 아니다)
  (3) 로봇 둘레 칸의 깜빡임 수(같은 칸이 254 ↔ 254 아님으로 바뀐 횟수)
비용은 local_costmap/costmap(OccupancyGrid). Nav2 publisher가 0→0, 253→99, 254→100, 255→-1,
1~252→1+97(i-1)/251로 바꿔 내보내므로 단계(254/253/1~252/0)는 정확히 되돌리고 중간 값은 근사다.
시각은 bag 수신 시각(로봇 시계, 초).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
MPPI_YAML = REPO / "pode/pode_nav_config/params/mppi_a3.yaml"
BLOCK = "FollowPathMPPI_G_settle_A3_e_f_g"

# criteria.md 고정 값
CLEAR = (0.10, 0.15)
MOVING_VX = 0.01
SLOW_VX = 0.08
GOAL_EXCL_M = 0.3
POINT_STEP = 2  # CostCritic trajectory_point_step(A3g 블록)
# 몸 직사각형: base_footprint 기준 x -0.080 ~ 0.040(0.12 m), y ±0.056(0.112 m).
# local footprint 다각형(x -0.076 ~ 0.040, y ±0.056)을 덮는다(회전 중심이 앞쪽).
BODY = (-0.080, 0.040, -0.056, 0.056)
FLICK_R = 0.30  # 로봇 둘레 반경 m
FLICK_S = 2.0  # 깜빡임을 세는 창(표본 시각 앞) s

STAGES = ("254", "253", "mid", "free", "unk")


def read_block(path: Path = MPPI_YAML, block: str = BLOCK) -> tuple[int, float]:
    """mppi_a3.yaml에서 블록의 time_steps · model_dt(블록 줄 들여쓰기 아래 첫 값)."""
    lines = path.read_text(encoding="utf-8").splitlines()
    start = next(i for i, l in enumerate(lines) if l.strip() == f"{block}:")
    ind = len(lines[start]) - len(lines[start].lstrip())
    vals = {}
    for l in lines[start + 1:]:
        if l.strip() and len(l) - len(l.lstrip()) <= ind:
            break
        m = re.match(r"\s+(time_steps|model_dt):\s*([0-9.]+)", l)
        if m and m.group(1) not in vals:
            vals[m.group(1)] = m.group(2)
    return int(vals["time_steps"]), float(vals["model_dt"])


# ---- 비용 단계 ----
def cost_to_occ(c: int) -> int:
    """Nav2 Costmap2DPublisher cost_translation_table_ 그대로."""
    return {0: 0, 253: 99, 254: 100, 255: -1}.get(c, 1 + (97 * (c - 1)) // 251 if 1 <= c <= 252 else 0)


# OccupancyGrid 값 v(-1..100) → 비용. 1~98은 그 값을 내는 가장 작은 비용(근사)
_OCC2COST = {}
for _c in range(255, -1, -1):
    _OCC2COST[cost_to_occ(_c)] = _c


def occ_to_cost(v: int) -> int:
    return _OCC2COST[int(v)]


def cost_stage(c: int) -> str:
    if c == 255:
        return "unk"
    if c >= 253:
        return str(c)
    return "mid" if c >= 1 else "free"


def occ_stage(v: int) -> str:
    return cost_stage(occ_to_cost(v))


@dataclass
class Grid:
    t: float
    ox: float
    oy: float
    res: float
    data: np.ndarray  # (h, w) int16, OccupancyGrid 값
    frame: str = ""

    def cell(self, x: float, y: float):
        i, j = math.floor((x - self.ox) / self.res), math.floor((y - self.oy) / self.res)
        h, w = self.data.shape
        return (i, j) if 0 <= i < w and 0 <= j < h else None

    def value(self, x: float, y: float) -> int:
        c = self.cell(x, y)
        return -1 if c is None else int(self.data[c[1], c[0]])  # 창 밖은 CostCritic처럼 255(모름)


def apply_update(g: Grid, t: float, x: int, y: int, w: int, h: int, data) -> Grid:
    d = g.data.copy()
    d[y:y + h, x:x + w] = np.asarray(data, dtype=np.int16).reshape(h, w)
    return Grid(t, g.ox, g.oy, g.res, d, g.frame)


# ---- (1) 몸 직사각형 ----
def body_max(g: Grid, x: float, y: float, yaw: float, rect=BODY) -> int:
    """중심이 직사각형 안에 드는 칸과 로봇 중심 칸 가운데 최대 비용(창 밖 칸은 255)."""
    x0, x1, y0, y1 = rect
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(x + c * a - s * b, y + s * a + c * b) for a in (x0, x1) for b in (y0, y1)]
    best = occ_to_cost(g.value(x, y))
    r = g.res
    h, w = g.data.shape
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    for i in range(math.floor((min(xs) - g.ox) / r), math.floor((max(xs) - g.ox) / r) + 1):
        for j in range(math.floor((min(ys) - g.oy) / r), math.floor((max(ys) - g.oy) / r) + 1):
            cx, cy = g.ox + (i + 0.5) * r - x, g.oy + (j + 0.5) * r - y
            a, b = c * cx + s * cy, -s * cx + c * cy  # 로봇 틀로
            if x0 <= a <= x1 and y0 <= b <= y1:
                best = max(best, occ_to_cost(g.data[j, i]) if 0 <= i < w and 0 <= j < h else 255)
    return best


# ---- (2) 근사 궤적 ----
def rollout(x: float, y: float, yaw: float, vx: float, wz: float, steps: int, dt: float,
            step: int = POINT_STEP) -> list[tuple[float, float]]:
    """명령을 그대로 굴린 점 k = 1..steps(Nav2처럼 위치는 앞 걸음 yaw로 적분), 그 가운데 index 0, step, ...
    점 수 = floor(steps / step)(CostCritic traj_len)."""
    pts = []
    for _ in range(steps):
        x += vx * math.cos(yaw) * dt
        y += vx * math.sin(yaw) * dt
        yaw += wz * dt
        pts.append((x, y))
    return pts[0:(steps // step) * step:step]


def stage_counts(g: Grid, pts) -> dict[str, int]:
    out = dict.fromkeys(STAGES, 0)
    for px, py in pts:
        out[occ_stage(g.value(px, py))] += 1
    return out


# ---- (3) 깜빡임 ----
def flip_points(a: Grid, b: Grid) -> np.ndarray:
    """a → b에서 254 ↔ 254 아님이 바뀐 세계 칸 중심(N, 2). 겹친 칸만 본다."""
    if abs(a.res - b.res) > 1e-9:
        return np.zeros((0, 2))
    r = a.res
    di, dj = round((b.ox - a.ox) / r), round((b.oy - a.oy) / r)  # b 칸 (i, j) = a 칸 (i + di, j + dj)
    ha, wa = a.data.shape
    hb, wb = b.data.shape
    i0, i1 = max(0, -di), min(wb, wa - di)
    j0, j1 = max(0, -dj), min(hb, ha - dj)
    if i0 >= i1 or j0 >= j1:
        return np.zeros((0, 2))
    lb = b.data[j0:j1, i0:i1] == 100
    la = a.data[j0 + dj:j1 + dj, i0 + di:i1 + di] == 100
    jj, ii = np.nonzero(la != lb)
    return np.stack([b.ox + (ii + i0 + 0.5) * r, b.oy + (jj + j0 + 0.5) * r], axis=1)


class Flicker:
    def __init__(self, grids: list[Grid]):
        self.t = [g.t for g in grids[1:]]
        self.pts = [flip_points(a, b) for a, b in zip(grids, grids[1:])]

    def count(self, t: float, x: float, y: float, r: float = FLICK_R, win: float = FLICK_S) -> int:
        lo, hi = bisect.bisect_right(self.t, t - win), bisect.bisect_right(self.t, t)
        n = 0
        for p in self.pts[lo:hi]:
            if len(p):
                n += int(np.count_nonzero(np.hypot(p[:, 0] - x, p[:, 1] - y) <= r))
        return n


# ---- 표본 고르기 ----
def scan_min(ranges, rmin: float, rmax: float):
    v = [r for r in ranges if rmin <= r <= rmax]
    return min(v) if v else None


def last_before(ts: list, t: float) -> int:
    return bisect.bisect_right(ts, t) - 1


def classify(vx: float, clear, goal_d) -> str | None:
    """표본 무리: None(뺌) · 'slow' · 'fast'."""
    if vx <= MOVING_VX or clear is None or not (CLEAR[0] <= clear < CLEAR[1]):
        return None
    if goal_d is None or goal_d < GOAL_EXCL_M:
        return None
    return "slow" if vx < SLOW_VX else "fast"


def verdict(slow: dict, fast: dict) -> tuple[str, float | None, float | None]:
    """무리마다 합친 단계 수 → (판정, 느린 비율, 빠른 비율)."""
    def ratio(d):
        n = sum(d.values())
        return None if n == 0 else (d["254"] + d["253"]) / n
    rs, rf = ratio(slow), ratio(fast)
    if rs is None or rf is None:
        return "판정 못 함", rs, rf
    if rf == 0:
        return ("비용 가설 지지" if rs > 0 else "지지 안 함"), rs, rf
    return ("비용 가설 지지" if rs >= 2 * rf else "지지 안 함"), rs, rf


# ---- bag 읽기 층(rosbag2) ----
def _frame(name: str) -> str:
    return name.strip("/").split("/")[-1]


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def read_bag(path: Path, ns: str) -> tuple[dict[str, list], dict[str, tuple[int, float]]]:
    """필요한 토픽 [(t, msg)]와 local costmap 토픽의 (메시지 수, Hz)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    keys = {"cmd_vel": "cmd_vel", "odom": "odom", "scan": "scan", "tf": "tf", "plan": "plan",
            "selector": "controller_selector", "costmap": "local_costmap/costmap",
            "updates": "local_costmap/costmap_updates"}
    topics = {f"{ns}/{v}": k for k, v in keys.items()}
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    sel = sorted(set(topics) & set(types))
    r.set_filter(rosbag2_py.StorageFilter(topics=sel))
    cls = {k: get_message(types[k]) for k in sel}
    out: dict[str, list] = {k: [] for k in keys}
    while r.has_next():
        topic, data, stamp = r.read_next()
        if topic in cls:
            out[topics[topic]].append((stamp * 1e-9, deserialize_message(data, cls[topic])))
    rates = {}
    for name in sorted(n for n in types if "/local_costmap/" in n):
        ts = [t for t, _ in out[topics[name]]] if name in topics else []
        rates[name] = (len(ts), (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0)
    return out, rates


def grids_from(costmaps: list, updates: list) -> list[Grid]:
    """full costmap과 update를 시각 순으로 합쳐 시각마다 한 장."""
    ev = [(t, 0, m) for t, m in costmaps] + [(t, 1, m) for t, m in updates]
    ev.sort(key=lambda e: (e[0], e[1]))
    out: list[Grid] = []
    for t, kind, m in ev:
        if kind == 0:
            i = m.info
            out.append(Grid(t, i.origin.position.x, i.origin.position.y, i.resolution,
                            np.asarray(m.data, dtype=np.int16).reshape(i.height, i.width), _frame(m.header.frame_id)))
        elif out:
            out.append(apply_update(out[-1], t, m.x, m.y, m.width, m.height, m.data))
    return out


class Poses:
    """odom 토픽 선형 보간(odom 틀)과 map 자세(tf map→odom 직전 값 ∘ odom)."""

    def __init__(self, odom: list, tf: list):
        self.ot = [t for t, _ in odom]
        self.ox = [m.pose.pose.position.x for _, m in odom]
        self.oy = [m.pose.pose.position.y for _, m in odom]
        yaws, prev = [], None
        for _, m in odom:
            a = _yaw(m.pose.pose.orientation)
            a = a if prev is None else prev + _wrap(a - prev)
            yaws.append(a)
            prev = a
        self.oyaw = yaws
        self.frame = _frame(odom[0][1].header.frame_id) if odom else ""
        mo = sorted((t, x.transform.translation.x, x.transform.translation.y, _yaw(x.transform.rotation))
                    for t, m in tf for x in m.transforms
                    if _frame(x.header.frame_id) == "map" and _frame(x.child_frame_id) == self.frame)
        self.mo, self.mt = mo, [a[0] for a in mo]

    def _interp(self, t: float, ys: list) -> float:
        i = bisect.bisect_right(self.ot, t)
        if i <= 0:
            return ys[0]
        if i >= len(self.ot):
            return ys[-1]
        t0, t1 = self.ot[i - 1], self.ot[i]
        u = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        return ys[i - 1] + u * (ys[i] - ys[i - 1])

    def odom_pose(self, t: float):
        return self._interp(t, self.ox), self._interp(t, self.oy), _wrap(self._interp(t, self.oyaw))

    def map_xy(self, t: float):
        i = last_before(self.mt, t)
        if i < 0:
            return None
        _, mx, my, myaw = self.mo[i]
        x, y, _ = self.odom_pose(t)
        c, s = math.cos(myaw), math.sin(myaw)
        return mx + c * x - s * y, my + s * x + c * y


def analyze(topics: dict[str, list], steps: int, dt: float, tag: str = "") -> tuple[list[dict], dict]:
    """표본 행과 뺀 수. topics는 read_bag 꼴({키: [(t, msg)]})."""
    grids = grids_from(topics["costmap"], topics["updates"])
    P = Poses(topics["odom"], topics["tf"])
    if grids and P.frame and grids[0].frame != P.frame:
        raise SystemExit(f"costmap 틀 {grids[0].frame} ≠ odom 틀 {P.frame}: 자세를 맞출 수 없다")
    gt = [g.t for g in grids]
    fl = Flicker(grids)
    sel = sorted((t, m.data) for t, m in topics["selector"])
    st = [t for t, _ in sel]
    scans = topics["scan"]
    sct = [t for t, _ in scans]
    plans = [(t, m.poses[-1].pose.position.x, m.poses[-1].pose.position.y) for t, m in topics["plan"] if m.poses]
    pt = [p[0] for p in plans]
    rows, dropped = [], {"no_costmap": 0, "no_plan_or_map_tf": 0, "no_odom": 0}
    for t, m in topics["cmd_vel"]:
        tw = getattr(m, "twist", m)
        vx, wz = tw.linear.x, tw.angular.z
        if vx <= MOVING_VX:
            continue
        j = last_before(sct, t)
        clear = scan_min(scans[j][1].ranges, scans[j][1].range_min, scans[j][1].range_max) if j >= 0 else None
        if clear is None or not (CLEAR[0] <= clear < CLEAR[1]):
            continue
        if not P.ot:
            dropped["no_odom"] += 1
            continue
        k, mxy = last_before(pt, t), P.map_xy(t)
        if k < 0 or mxy is None:
            dropped["no_plan_or_map_tf"] += 1
            continue
        goal_d = math.hypot(mxy[0] - plans[k][1], mxy[1] - plans[k][2])
        group = classify(vx, clear, goal_d)
        if group is None:
            continue
        gi = last_before(gt, t)
        if gi < 0:
            dropped["no_costmap"] += 1
            continue
        g = grids[gi]
        x, y, yaw = P.odom_pose(t)
        i = last_before(st, t)
        sc = stage_counts(g, rollout(x, y, yaw, vx, wz, steps, dt))
        bc = body_max(g, x, y, yaw)
        rows.append({"bag": tag, "t": round(t, 3), "controller": sel[i][1] if i >= 0 else "",
                     "vx": round(vx, 4), "wz": round(wz, 4), "clear": round(clear, 3), "goal_d": round(goal_d, 3),
                     "group": group, "costmap_age_s": round(t - g.t, 3),
                     "body_cost": bc, "body_stage": cost_stage(bc),
                     **{f"r{s}": sc[s] for s in STAGES}, "flicker": fl.count(t, x, y)})
    return rows, dropped


# ---- 보고 ----
def table(rows: list[dict]) -> list[str]:
    out = ["| controller | 무리 | 표본 | vx 평균 | (2) 근사 궤적 점 254 / 253 / 1~252 / 0 / 모름 | **(2) 253 · 254 비율** "
           "| (1) 몸 아래 최대 단계 254 / 253 / 1~252 / 0 / 모름 | (1) 몸 아래 최대 비용 평균(근사) | (3) 깜빡임 평균 · 최대 "
           "| costmap 나이 평균 · 최대 s |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for ctl in sorted({r["controller"] for r in rows}):
        for grp in ("slow", "fast"):
            rr = [r for r in rows if r["controller"] == ctl and r["group"] == grp]
            if not rr:
                out.append(f"| {ctl} | {grp} | 0 | - | - | - | - | - | - | - |")
                continue
            tot = {s: sum(r[f"r{s}"] for r in rr) for s in STAGES}
            n = sum(tot.values())
            pts = " / ".join(f"{tot[s] / n:.1%}" for s in STAGES)
            bs = " / ".join(f"{sum(r['body_stage'] == s for r in rr) / len(rr):.1%}" for s in STAGES)
            out.append(f"| {ctl} | {grp} | {len(rr)} | {sum(r['vx'] for r in rr) / len(rr):.3f} | {pts} "
                       f"| **{(tot['254'] + tot['253']) / n:.1%}** | {bs} "
                       f"| {sum(r['body_cost'] for r in rr) / len(rr):.0f} "
                       f"| {sum(r['flicker'] for r in rr) / len(rr):.1f} · {max(r['flicker'] for r in rr)} "
                       f"| {sum(r['costmap_age_s'] for r in rr) / len(rr):.2f} · {max(r['costmap_age_s'] for r in rr):.2f} |")
    return out


def report(per_bag: dict, steps: int, dt: float, target: str = BLOCK) -> tuple[str, str]:
    allrows = [r for v in per_bag.values() for r in v["rows"]]
    tgt = [r for r in allrows if r["controller"] == target]
    agg = {g: {s: sum(r[f"r{s}"] for r in tgt if r["group"] == g) for s in STAGES} for g in ("slow", "fast")}
    v, rs, rf = verdict(agg["slow"], agg["fast"])
    f = lambda x: "-" if x is None else f"{x:.1%}"
    L = [f"# 장애물 옆 감속 원인 분석 결과 ({', '.join(per_bag)})", "",
         f"판정(criteria.md, {target}, bag 합침): **{v}** — 느린 253 · 254 비율 {f(rs)}, 빠른 {f(rf)}"
         f"(기준: 느린 ≥ 2 × 빠른)", "",
         f"- 표본: cmd vx > {MOVING_VX}, 라이다 최솟값 {CLEAR[0]:.2f} ~ {CLEAR[1]:.2f} m, plan 끝점 {GOAL_EXCL_M} m 안 뺌, "
         f"느린 = vx < {SLOW_VX}.",
         f"- (2)는 그 시각 명령을 {steps}걸음 × {dt} s 단순 굴린 **근사 궤적**이다(MPPI가 실제로 고른 궤적이 아님). "
         f"{POINT_STEP}걸음마다 {steps // POINT_STEP}점, 중심 칸 비용.",
         f"- (1)은 몸 직사각형 x {BODY[0]} ~ {BODY[1]}, y {BODY[2]} ~ {BODY[3]} m(base_footprint 기준) 안 칸 중심과 로봇 중심 칸의 최대. "
         "비용 값은 OccupancyGrid에서 되돌린 근사(단계는 정확).",
         f"- (3)은 표본 앞 {FLICK_S} s 안 연속한 costmap 두 장 사이 254 ↔ 254 아님이 바뀐, 로봇 {FLICK_R} m 안 칸 수의 합(기록만).",
         ""]
    for name, v_ in per_bag.items():
        L += [f"## {name}", "", "| 토픽 | 메시지 수 | Hz(첫 ~ 끝) |", "|---|---|---|"]
        L += [f"| {k} | {n} | {hz:.2f} |" for k, (n, hz) in v_["rates"].items()] or ["| (local costmap 토픽 없음) | 0 | - |"]
        L += ["", f"뺀 표본: {v_['dropped']}", ""] + table(v_["rows"]) + [""]
    L += ["## 합침", ""] + table(allrows) + [""]
    return "\n".join(L), v


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--out", default=str(HERE / "out"))
    ap.add_argument("--ns", default="/pode2")
    a = ap.parse_args(argv)
    steps, dt = read_block()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    per_bag = {}
    for b in a.bags:
        name = Path(b).resolve().name
        topics, rates = read_bag(Path(b), a.ns)
        rows, dropped = analyze(topics, steps, dt, name)
        per_bag[name] = {"rows": rows, "rates": rates, "dropped": dropped}
        with open(out / f"samples_{name}.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]) if rows else ["bag"])
            w.writeheader()
            w.writerows(rows)
    text, v = report(per_bag, steps, dt)
    (out / "report.md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main(sys.argv[1:])
