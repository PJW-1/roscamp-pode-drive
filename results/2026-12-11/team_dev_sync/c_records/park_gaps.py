"""주차 칸 P-1 · P-2 마커 도킹 동안 몸과 진열대 · 벽 사이 틈을 사각형 몸으로 다시 잰다(기록 전용, ROS 없음).

- 몸: pode_nav_config nav2_params.yaml의 local_costmap footprint(base_footprint 틀)를 읽어
  그 다각형(poly)과 그것을 감싸는 사각형(rect, 0.116 x 0.112, 가운데가 base_footprint보다 0.018 뒤)을 쓴다.
  사용자가 말한 0.12 x 0.112(rect12, 같은 가운데)도 참고로 잰다. 원(disc, 반지름 0.085)은 대역 body_gaps와 같다.
- 진열대 · 벽: 대역 body_gaps와 같은 출처(site.shelves + site.sim_shelves, site.bounds()).
- 자세 줄: G4 판에는 bag이 없어서, 대역 자신의 park_plan / park_step(1284ed4ed)을 이상적인 외바퀴 모형으로
  0.02 s마다 밟아 다시 만든다(모형). 출발 자세는 모르므로 격자로 훑고, 기록된 끝 오차(ex_cm, ey_cm)와
  원 틈(min_shelf_m, min_wall_m)과 robots.csv 출발 자리에 맞는 출발만 남긴다.
- 나중에 실제 자세 줄(H4 bag의 /<pode>/sim/truth)에 쓸 때는 measure()에 (t, x, y, yaw[, phase]) 줄을 넘긴다.
  --bag을 주면 rosbag2_py로 읽는다(WSL ROS jazzy 환경에서만).

쓰기: python park_gaps.py            # 표를 data/park_gaps_table.md, data/park_gaps.csv로
      python park_gaps.py --bag <bag 폴더> --robot pode3 --t0 200 --t1 220   # 실제 자세 줄의 틈
"""
from __future__ import annotations

import argparse
import csv
import importlib.util
import math
import re
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(REPO / "pc" / "fleet_core"))
sys.path.insert(0, str(REPO / "sim" / "fleet_gz_sim"))

from fleet_core.fleet_map.fleet_map import BODY_RADIUS_M, load_fleet_map  # noqa: E402
from fleet_core.fleet_map.geometry import point_rect_distance, wall_gap  # noqa: E402

STAND_IN_REV = "1284ed4ed"
STAND_IN_PATH = "sim/fleet_gz_sim/fleet_gz_sim/dock_stand_in.py"
DT = 0.02  # 대역 _park 고리의 time.sleep(0.02)
RUNS = {"a4_run1": "넷째 run1", "a6_run1": "여섯째 run1", "a6_run2": "여섯째 run2"}
GAP_PHASES = ("turn", "reverse", "done")  # 대역이 틈을 재는 단계(stand_in_node.py _park)


# ---- 몸 모양 ----
def footprint_from_repo() -> list[tuple[float, float]]:
    text = (REPO / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml").read_text(encoding="utf-8")
    block = text.split("local_costmap:", 1)[1].split("global_costmap:", 1)[0]
    raw = re.search(r'footprint:\s*"(\[\[.*?\]\])"', block).group(1)
    return [tuple(map(float, p.split(","))) for p in re.findall(r"\[([^\[\]]+)\]", raw)]


def shapes() -> dict[str, list[tuple[float, float]]]:
    poly = footprint_from_repo()
    x0, x1 = min(p[0] for p in poly), max(p[0] for p in poly)
    y0, y1 = min(p[1] for p in poly), max(p[1] for p in poly)
    cx = (x0 + x1) / 2
    rect = [(x1, y1), (x0, y1), (x0, y0), (x1, y0)]
    rect12 = [(cx + 0.06, 0.056), (cx - 0.06, 0.056), (cx - 0.06, -0.056), (cx + 0.06, -0.056)]
    return {"rect": rect, "poly": poly, "rect12": rect12}


def placed(shape, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return [(pose[0] + c * x - s * y, pose[1] + s * x + c * y) for x, y in shape]


# ---- 볼록 다각형과 축 정렬 사각형 사이 부호 있는 틈(겹치면 SAT 최소 겹침의 음수) ----
def _seg_dist(p, a, b):
    ux, uy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ux + (p[1] - a[1]) * uy) / (ux * ux + uy * uy)))
    return math.hypot(p[0] - a[0] - t * ux, p[1] - a[1] - t * uy)


def poly_rect_gap(poly, rect) -> float:
    box = [(rect[0], rect[1]), (rect[2], rect[1]), (rect[2], rect[3]), (rect[0], rect[3])]
    overlap = math.inf
    for shape in (poly, box):
        for i in range(len(shape)):
            a, b = shape[i], shape[(i + 1) % len(shape)]
            nx, ny = b[1] - a[1], a[0] - b[0]
            n = math.hypot(nx, ny)
            nx, ny = nx / n, ny / n
            pa = [x * nx + y * ny for x, y in poly]
            pb = [x * nx + y * ny for x, y in box]
            # 이 축에서 떼어 놓는 데 드는 최소 이동(한쪽이 다른 쪽을 품어도 맞다)
            o = min(max(pa) - min(pb), max(pb) - min(pa))
            if o <= 0:  # 가르는 축이 있다: 떨어져 있으니 꼭짓점-변 거리의 최소
                return min(
                    min(_seg_dist(p, box[j], box[(j + 1) % 4]) for j in range(4) for p in poly),
                    min(_seg_dist(q, poly[j], poly[(j + 1) % len(poly)])
                        for j in range(len(poly)) for q in box))
            overlap = min(overlap, o)
    return -overlap


def gaps_at(site, pose, shape) -> tuple[float, float]:
    """(진열대 틈, 벽 틈) m. shape가 None이면 대역 body_gaps와 같은 원."""
    shelves = dict.fromkeys(tuple(r) for r in (*site.shelves, *site.sim_shelves))
    if shape is None:
        return (min(point_rect_distance(r, pose[0], pose[1]) for r in shelves) - BODY_RADIUS_M,
                wall_gap(site.bounds(), pose[0], pose[1]) - BODY_RADIUS_M)
    pts = placed(shape, pose)
    return (min(poly_rect_gap(pts, r) for r in shelves),
            min(wall_gap(site.bounds(), x, y) for x, y in pts))


def measure(site, poses, shape, phases=None) -> dict:
    """poses: (t, x, y, yaw[, phase]) 줄. phases가 있으면 그 단계 줄만 본다.
    {'shelf': (틈, 줄), 'wall': (틈, 줄)}을 돌려준다."""
    best = {"shelf": (math.inf, None), "wall": (math.inf, None)}
    shelves = list(dict.fromkeys(tuple(r) for r in (*site.shelves, *site.sim_shelves)))
    reach = 0.0 if shape is None else max(math.hypot(x, y) for x, y in shape)
    for row in poses:
        if phases is not None and (len(row) < 5 or row[4] not in phases):
            continue
        if shape is None:
            sh, wa = gaps_at(site, row[1:4], None)
        else:
            # 몸 꼭짓점은 base_footprint에서 reach 안이라, 지금 최소가 양수이고 가운데 거리 - reach가 그보다 크면
            # 그 진열대는 틈이 더 클 수밖에 없다. 겹침(음수)을 찾은 뒤에는 거르지 않는다
            low = best["shelf"][0]
            near = [r for r in shelves if low < 0 or point_rect_distance(r, row[1], row[2]) - reach < low]
            pts = placed(shape, row[1:4])
            sh = min((poly_rect_gap(pts, r) for r in near), default=math.inf)
            wa = min(wall_gap(site.bounds(), x, y) for x, y in pts)
        if sh < best["shelf"][0]:
            best["shelf"] = (sh, row)
        if wa < best["wall"][0]:
            best["wall"] = (wa, row)
    return best


# ---- 대역 주차 동작 모형 ----
def load_stand_in(path: str | None):
    if path is None:
        text = subprocess.run(["git", "-C", str(REPO), "show", f"{STAND_IN_REV}:{STAND_IN_PATH}"],
                              check=True, capture_output=True, text=True, encoding="utf-8").stdout
        tmp = Path(tempfile.mkdtemp()) / "dock_stand_in_1284ed4ed.py"
        tmp.write_text(text, encoding="utf-8")
        path = str(tmp)
    spec = importlib.util.spec_from_file_location("dock_stand_in_rev", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod  # dataclass가 모듈을 찾는다
    spec.loader.exec_module(mod)
    return mod


def simulate(mod, plan, start, dt=DT):
    """이상적인 외바퀴: 명령이 곧바로 속도가 되고 미끄럼 · 지연이 없다. (t, x, y, yaw, phase) 줄."""
    x, y, yaw = start
    step, t, out = "approach", 0.0, []
    while t <= mod.PARK_LIMIT_S:
        step, v, w = mod.park_step(plan, step, (x, y, yaw))
        out.append((t, x, y, yaw, step))
        if step == "done":
            break
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = math.remainder(yaw + w * dt, math.tau)
        t += dt
    return out


# ---- 기록 읽기 ----
def park_cases():
    cases = []
    for run in RUNS:
        d = HERE / "data" / run
        events = list(csv.reader(open(d / "events.csv", encoding="utf-8")))[1:]
        robots = list(csv.DictReader(open(d / "robots.csv", encoding="utf-8")))
        for line in open(d / "launch_no_bridge.log", encoding="utf-8"):
            m = re.search(r"PARK_DOCK robot=(\S+) dock=(\S+) ok=(\d) ex_cm=(\S+) ey_cm=(\S+) "
                          r"min_shelf_m=(\S+) min_wall_m=(\S+)", line)
            if not m:
                continue
            robot, spot = m.group(1), m.group(2)
            front = next(float(e[0]) for e in events
                         if e[2] == robot and e[3] == "DOCK_FRONT" and f"into {spot}" in e[4])
            docked = next(float(e[0]) for e in events
                          if e[2] == robot and e[3] == "DOCKED" and f"at {spot}" in e[4])
            seen = [r for r in robots if r["robot"] == robot and front <= float(r["time_s"]) <= docked]
            cases.append({"run": run, "robot": robot, "spot": spot, "front_s": front, "docked_s": docked,
                          "ex_cm": float(m.group(4)), "ey_cm": float(m.group(5)),
                          "disc_shelf": float(m.group(6)), "disc_wall": float(m.group(7)),
                          "samples": [(float(r["time_s"]), float(r["x"]), float(r["y"])) for r in seen]})
    return cases


def frange(a, b, step):
    n = int(round((b - a) / step))
    return [a + i * step for i in range(n + 1)]


def fit_starts(mod, site, case, plan):
    """출발 격자 중 기록과 맞는 것들: 끝 오차 0.3 cm, 원 틈 3 mm, 첫 robots.csv 자리에서 3.5 cm 안."""
    ex0, ey0 = site.node_pose(site.fronts[case["spot"]].node)
    first = case["samples"][0][1:]
    kept = []
    for dx in frange(-0.06, 0.06, 0.005):
        for y in frange(ey0 - 0.03, ey0 + 0.03, 0.015):
            if math.dist((ex0 + dx, y), first) > 0.035:
                continue
            for dyaw in frange(-30.0, 30.0, 2.5):
                start = (ex0 + dx, y, plan.face + math.radians(dyaw))
                path = simulate(mod, plan, start)
                end = path[-1]
                if end[4] != "done":
                    continue
                if (abs((end[1] - plan.end[0]) * 100 - case["ex_cm"]) > 0.3
                        or abs((end[2] - plan.end[1]) * 100 - case["ey_cm"]) > 0.3):
                    continue
                disc = measure(site, path, None, GAP_PHASES)
                if (abs(disc["shelf"][0] - case["disc_shelf"]) > 0.003
                        or abs(disc["wall"][0] - case["disc_wall"]) > 0.003):
                    continue
                kept.append((start, path))
    return kept


def fmt_pose(row):
    return f"({row[1]:.3f}, {row[2]:.3f}, {math.degrees(row[3]):.0f}°) {row[4]}"


def table(stand_in: str | None):
    site = load_fleet_map("v7")
    mod = load_stand_in(stand_in)
    sh = shapes()
    rows, csv_rows = [], []
    for case in park_cases():
        plan = mod.park_plan(site, case["spot"])
        ideal_start = (*site.node_pose(site.fronts[case["spot"]].node), plan.face)
        ideal = simulate(mod, plan, ideal_start)
        kept = fit_starts(mod, site, case, plan)
        res = {}
        for label, path in [("ideal", ideal)] + [(f"fit{i}", p) for i, (_, p) in enumerate(kept)]:
            res[label] = {name: measure(site, path, shape) for name, shape in sh.items()}
            res[label]["disc"] = measure(site, path, None, GAP_PHASES)
            res[label]["end"] = path[-1]
        fits = [k for k in res if k != "ideal"]
        worst = min(fits, key=lambda k: res[k]["rect"]["shelf"][0]) if fits else None
        worst_w = min(fits, key=lambda k: res[k]["rect"]["wall"][0]) if fits else None

        def band(name, key):
            vals = [res[k][name][key][0] for k in fits]
            return f"{min(vals):.3f} ~ {max(vals):.3f}" if vals else "-"
        rows.append(case | {"n_fit": len(fits), "ideal": res["ideal"], "worst": res.get(worst),
                            "worst_w": res.get(worst_w),
                            "band": {(n, g): band(n, g) for n in ("rect", "poly", "disc")
                                     for g in ("shelf", "wall")}})
        for k in res:
            r = res[k]
            csv_rows.append([case["run"], case["spot"], case["robot"], k,
                             f"{(r['end'][1] - plan.end[0]) * 100:.2f}", f"{(r['end'][2] - plan.end[1]) * 100:.2f}",
                             *(f"{r[n][g][0]:.4f}" for n in ("disc", "rect", "poly", "rect12")
                               for g in ("shelf", "wall")),
                             fmt_pose(r["rect"]["shelf"][1]), fmt_pose(r["rect"]["wall"][1])])
    return rows, csv_rows


def write(rows, csv_rows):
    out = HERE / "data"
    with open(out / "park_gaps.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["run", "spot", "robot", "start", "ex_cm", "ey_cm",
                    "disc_shelf", "disc_wall", "rect_shelf", "rect_wall", "poly_shelf", "poly_wall",
                    "rect12_shelf", "rect12_wall", "rect_shelf_at", "rect_wall_at"])
        w.writerows(csv_rows)
    lines = ["| 판 | 칸 (로봇) | 원 틈 기록(PARK_DOCK) 진열대 / 벽 m | 맞는 출발 수 | 사각형 진열대 틈 m (맞는 출발 범위) "
             "| 가장 좁을 때 자세 · 단계 | 사각형 벽 틈 m (범위) | 가장 좁을 때 자세 · 단계 "
             "| 다각형 진열대 / 벽 m (범위) | 이상 출발(E-x, 남쪽) 사각형 진열대 / 벽 m |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        wv, ww, idl, b = r["worst"], r["worst_w"], r["ideal"], r["band"]
        head = f"| {RUNS[r['run']]} | {r['spot']} ({r['robot']}) | {r['disc_shelf']:.3f} / {r['disc_wall']:.3f} | {r['n_fit']} "
        tail = f"| {idl['rect']['shelf'][0]:.3f} / {idl['rect']['wall'][0]:.3f} |"
        if wv is None:
            lines.append(head + "| - | - | - | - | - " + tail)
            continue
        lines.append(head + f"| {b[('rect', 'shelf')]} | {fmt_pose(wv['rect']['shelf'][1])} "
                     f"| {b[('rect', 'wall')]} | {fmt_pose(ww['rect']['wall'][1])} "
                     f"| {b[('poly', 'shelf')]} / {b[('poly', 'wall')]} " + tail)
    (out / "park_gaps_table.md").write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print("\n".join(lines))


# ---- 실제 자세 줄(bag) ----
def bag_poses(bag: str, robot: str, t0: float, t1: float):
    import rosbag2_py  # WSL ROS jazzy
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=""), rosbag2_py.ConverterOptions("", ""))
    topic = f"/{robot}/sim/truth"
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, Odometry)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t0 <= t <= t1:
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            out.append((t, msg.pose.pose.position.x, msg.pose.pose.position.y, yaw))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stand-in", help="dock_stand_in.py 경로(없으면 git show 1284ed4ed)")
    ap.add_argument("--bag")
    ap.add_argument("--robot")
    ap.add_argument("--t0", type=float, default=0.0)
    ap.add_argument("--t1", type=float, default=math.inf)
    a = ap.parse_args()
    if a.bag:
        site = load_fleet_map("v7")
        poses = bag_poses(a.bag, a.robot, a.t0, a.t1)
        print(f"{len(poses)} truth poses")
        for name, shape in list(shapes().items()) + [("disc", None)]:
            m = measure(site, poses, shape)
            print(name, {k: (round(v[0], 4), v[1]) for k, v in m.items()})
        return
    write(*table(a.stand_in))


if __name__ == "__main__":
    main()
