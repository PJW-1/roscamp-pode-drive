#!/usr/bin/env python3
"""MPPI v2 Gazebo 칸별 대표 판 그림: RPP와 후보 controller를 나란히."""
import argparse
import glob
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import yaml

plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]

RPP = "FollowPathGoal"
RTF_MIN = 0.9
R1_OFFSET = 200
W_MIN = 0.02
COLORS = ["tab:blue", "tab:orange", "tab:green", "tab:red", "tab:purple"]
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", ".."))
ARENA = os.path.join(REPO, "pc", "fleet_core", "fleet_core", "data", "fleet_map_v7.yaml")
WALL = 0.05
PAD = 0.2  # 궤적 둘레 여유(m): 가까운 벽 · 진열대가 보이게


def arena_rects(path=ARENA):
    """경기장 벽 · 진열대 [(x0, y0, x1, y1)] (metrics.arena_rects와 같은 자료)."""
    if not os.path.exists(path):
        return []
    d = yaml.safe_load(open(path, encoding="utf-8"))
    x0, y0, x1, y1 = d["bounds"]
    walls = [(x0 - WALL, y0 - WALL, x1 + WALL, y0), (x0 - WALL, y1, x1 + WALL, y1 + WALL),
             (x0 - WALL, y0, x0, y1), (x1, y0, x1 + WALL, y1)]
    return walls + [tuple(r) for r in d.get("sim_shelves", d["shelves"])]


def scene_legs(config, legs):
    """완비 판에 있어야 할 구간 이름: 장면 yaml의 legs, legs가 없는 한 구간 장면이면 기록에 나온 이름.
    장면 파일이 없으면 멈춤(기록 합집합으로 대신하면 빠진 구간을 못 봄)."""
    if not config or not os.path.exists(config):
        raise FileNotFoundError(f"장면 파일 없음: {config!r}")
    sc = yaml.safe_load(open(config, encoding="utf-8"))
    names = [x["name"] for x in (sc or {}).get("legs") or [] if "name" in x]
    return names or sorted({d["leg"] for d in legs})


def short_name(ctrl):
    if ctrl == RPP:
        return "RPP"
    return ctrl.replace("FollowPathMPPI_", "")


def parse_cell_txt(path):
    """cell.txt 첫 줄 -> {cell, config, scenario, controllers}."""
    tok = open(path, encoding="utf-8").readline().split()
    out = {"cell": tok[1], "controllers": []}
    for i, t in enumerate(tok):
        if t in ("config", "scenario"):
            out[t] = tok[i + 1]
    if "controllers" in tok:
        i = tok.index("controllers") + 1
        while i < len(tok) and tok[i] != "repeats":
            out["controllers"].append(tok[i])
            i += 1
    return out


def load_legs(root, cell):
    """칸 폴더와 _r1 폴더의 구간 json을 읽는다. r1 판 번호는 +200."""
    legs = []
    for suffix, off in (("", 0), ("_r1", R1_OFFSET)):
        for p in sorted(glob.glob(os.path.join(root, cell + suffix, "legs", "*.json"))):
            d = json.load(open(p, encoding="utf-8"))
            d["repeat"] = int(d["repeat"]) + off
            legs.append(d)
    return legs


def leg_time(d):
    return d["t_end"] - d["t_start"]


def leg_rtf(d):
    return leg_time(d) / d["wall_s"] if d.get("wall_s") else 0.0


def group_runs(legs):
    """{controller: {repeat: {leg: 구간}}}"""
    runs = {}
    for d in legs:
        runs.setdefault(d["controller"], {}).setdefault(d["repeat"], {})[d["leg"]] = d
    return runs


def pick_repeat(runs_c, all_legs, mode):
    """대표 판 번호. 구간이 다 있고 rtf >= 0.9인 판만 본다. 없으면 None."""
    ok = []
    for rep, lg in runs_c.items():
        if set(lg) == set(all_legs) and all(leg_rtf(d) >= RTF_MIN for d in lg.values()):
            ok.append((sum(leg_time(d) for d in lg.values()), rep))
    if not ok:
        return None
    if mode == "worst":
        return max(ok, key=lambda a: (a[0], -a[1]))[1]
    ok.sort()
    mid = ok[(len(ok) - 1) // 2][0]
    return min(rep for t, rep in ok if t == mid)  # 가운데 시간이 같으면 작은 판 번호


def find_handovers(cmd):
    """넘김 시각: v==0, |w|>=0.02 뒤 처음 v!=0인 명령."""
    out, pending = [], False
    for t, v, w in cmd:
        if v == 0 and abs(w) >= W_MIN:
            pending = True
        elif v != 0 and pending:
            out.append(t)
            pending = False
    return out


def load_obstacles(config, scenario):
    """장면 yaml -> [{shape, size, path, moving}]"""
    sc = yaml.safe_load(open(config, encoding="utf-8"))
    movers = sc.get("movers") or {}
    out = []
    for name in (sc.get("scenarios") or {}).get(scenario, []):
        m = movers.get(name)
        if not m:
            continue
        path = m["path"]
        moving = float(m.get("speed", 0)) != 0 and len(path) > 1
        out.append({"shape": m["shape"], "size": m["size"], "path": path, "moving": moving})
    return out


def sorted_legs(lg):
    return sorted(lg.values(), key=lambda d: d["t_start"])


def draw_obstacles(ax, obs):
    for x0, y0, x1, y1 in arena_rects():  # 벽 · 진열대
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="0.85", ec="0.5", lw=0.6, zorder=0))
    for o in obs:
        if o["moving"]:  # 움직이는 장애물은 판마다 자리가 달라 경로(점선)만
            ax.plot([p[0] for p in o["path"]], [p[1] for p in o["path"]],
                    ":", color="0.3", lw=1.2, zorder=1, label="움직이는 장애물 경로")
            continue
        x, y = o["path"][0]
        kw = dict(fc="0.6", ec="k", alpha=0.7, lw=0.8, zorder=1)
        if o["shape"] == "box":
            sx, sy = o["size"][0], o["size"][1]
            ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, **kw))
        else:
            ax.add_patch(Circle((x, y), o["size"][0], **kw))
    if any(o["moving"] for o in obs):
        ax.legend(loc="upper right", fontsize=7)


def draw_traj(ax, legs, obs):
    draw_obstacles(ax, obs)
    for i, d in enumerate(legs):
        c = COLORS[i % len(COLORS)]
        ax.plot([p[1] for p in d["truth"]], [p[2] for p in d["truth"]], color=c, lw=1.5, zorder=3)
        s, g = d["start_cfg"], d["goal"]
        ax.plot(s["x"], s["y"], "o", color=c, mfc="w", zorder=4)
        ax.plot(g["x"], g["y"], "*", color=c, ms=11, zorder=4)
        yaw = math.radians(g["yaw_deg"])
        ax.annotate("", xy=(g["x"] + 0.08 * math.cos(yaw), g["y"] + 0.08 * math.sin(yaw)),
                    xytext=(g["x"], g["y"]),
                    arrowprops=dict(arrowstyle="->", color=c), zorder=4)
        for t in find_handovers(d["cmd"]):
            q = min(d["truth"], key=lambda p: abs(p[0] - t))
            ax.plot(q[1], q[2], "x", color="k", ms=8, mew=2, zorder=5)


def draw_cmd(axv, axw, legs, t0):
    for i, d in enumerate(legs):
        c = COLORS[i % len(COLORS)]
        t = [p[0] - t0 for p in d["cmd"]]
        axv.plot(t, [p[1] for p in d["cmd"]], color=c, lw=1)
        axw.plot(t, [p[2] for p in d["cmd"]], color=c, lw=1)
        for ax in (axv, axw):
            ax.axvline(d["t_start"] - t0, color="0.5", lw=0.8)
        for h in find_handovers(d["cmd"]):
            for ax in (axv, axw):
                ax.axvline(h - t0, color="k", ls=":", lw=1)
    axv.set_ylabel("v (m/s)")
    axw.set_ylabel("w (rad/s)")
    axw.set_xlabel("t (s)")


def column_title(ctrl, rep, legs):
    lines = [f"{short_name(ctrl)}  판 {rep}"]
    lines += [f"{d['leg']}: {d['status']} {leg_time(d):.1f}s" for d in legs]
    return "\n".join(lines)


def trajectory_limits(columns, obs):
    xs, ys = [], []
    for legs in columns:
        for d in legs:
            xs += [p[1] for p in d["truth"]] + [d["goal"]["x"], d["start_cfg"]["x"]]
            ys += [p[2] for p in d["truth"]] + [d["goal"]["y"], d["start_cfg"]["y"]]
    for o in obs:
        xs += [p[0] for p in o["path"]]
        ys += [p[1] for p in o["path"]]
    if not xs:
        return (0, 1), (0, 1)
    return (min(xs) - PAD, max(xs) + PAD), (min(ys) - PAD, max(ys) + PAD)


def plot_cell(cell, ctrls, picked, obs, mode, out_png):
    """picked: {controller: (repeat, {leg: 구간}) 또는 None}"""
    cols = [sorted_legs(picked[c][1]) if picked[c] else [] for c in ctrls]
    xl, yl = trajectory_limits(cols, obs)
    n = len(ctrls)
    fig = plt.figure(figsize=(4.6 * n, 9))
    gs = fig.add_gridspec(3, n, height_ratios=[3, 1, 1])
    tmax = max([d["t_end"] - legs[0]["t_start"] for legs in cols if legs for d in legs] or [1])
    vs = [p[1] for legs in cols for d in legs for p in d["cmd"]] or [0.0, 1.0]
    ws = [p[2] for legs in cols for d in legs for p in d["cmd"]] or [-1.0, 1.0]
    vlim = (min(vs) - 0.01, max(vs) + 0.01)  # 열마다 같은 세로축
    wlim = (min(ws) - 0.1, max(ws) + 0.1)
    for j, (c, legs) in enumerate(zip(ctrls, cols)):
        ax = fig.add_subplot(gs[0, j])
        axv = fig.add_subplot(gs[1, j])
        axw = fig.add_subplot(gs[2, j], sharex=axv)
        ax.set_xlim(*xl)
        ax.set_ylim(*yl)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(alpha=0.3)
        if not legs:
            ax.set_title(f"{short_name(c)}\n판 없음")
            continue
        draw_traj(ax, legs, obs)
        draw_cmd(axv, axw, legs, legs[0]["t_start"])
        axv.set_xlim(0, tmax)
        axv.set_ylim(*vlim)
        axw.set_ylim(*wlim)
        ax.set_title(column_title(c, picked[c][0], legs), fontsize=8)
    fig.suptitle(f"{cell} / {mode}")
    fig.tight_layout()
    fig.savefig(out_png, dpi=120)
    plt.close(fig)


def picks_entry(picked):
    if not picked:
        return None
    rep, lg = picked
    return {"repeat": rep, "legs": {n: {"status": d["status"], "time_s": round(leg_time(d), 3),
                                        "rtf": round(leg_rtf(d), 3)} for n, d in lg.items()}}


def run_cell(root, cell, out, modes):
    info = parse_cell_txt(os.path.join(root, cell, "cell.txt"))
    legs = load_legs(root, cell)
    runs = group_runs(legs)
    ctrls = list(dict.fromkeys([RPP] + info["controllers"]))
    cfg = info.get("config", "")
    all_legs = scene_legs(cfg, legs)
    obs = load_obstacles(cfg, info["scenario"])
    all_picks = {}
    for mode in modes:
        picked = {}
        for c in ctrls:
            rep = pick_repeat(runs.get(c, {}), all_legs, mode)
            picked[c] = (rep, runs[c][rep]) if rep is not None else None
        plot_cell(cell, ctrls, picked, obs, mode, os.path.join(out, f"{cell}_{mode}.png"))
        all_picks[mode] = {c: picks_entry(picked[c]) for c in ctrls}
    with open(os.path.join(out, f"{cell}_picks.json"), "w", encoding="utf-8") as f:
        json.dump(all_picks, f, ensure_ascii=False, indent=1)
    return all_picks


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--cells", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--pick", choices=["median", "worst", "both"], default="both")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    modes = ["median", "worst"] if a.pick == "both" else [a.pick]
    for cell in a.cells:
        picks = run_cell(a.root, cell, a.out, modes)
        for m, per in picks.items():
            print(cell, m, {short_name(c): (v["repeat"] if v else None) for c, v in per.items()})


if __name__ == "__main__":
    main()
