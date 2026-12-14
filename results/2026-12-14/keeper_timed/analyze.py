# ---- 12-14 실물 bag: 키퍼 재생(끔 = 지금 규칙) · 길 바꿈 · 막힘 칸 깜빡임 ----
# 쓰는 법: python3 analyze.py <load_bag.py가 만든 pkl 폴더> > tables.md
import math
import pickle
import sys
from collections import Counter, defaultdict

import numpy as np
from keeper_replay import CHANGES, replay
from route_8e95427a import check_route, distance_to

KEYS = ["s2_rs", "s2b_tb", "s3_pode1", "s3_pode3"]
FLIP_S = 10.0
SAME_M = 0.20
CELL_M = 0.2
HOLDS = (1.0, 2.0, 2.5, 3.0, 4.0)
NEAR_BLOCK_M = 0.10
WALL_EDGE_M = 0.03
OBST_PAD_M = 0.15
# 장애물(1단계 README 21행, bag 전역 costmap에서 지도 밖 막힘 칸): 가운데, 크기
OBSTACLES = [((1.35, 0.09), (0.20, 0.14)), ((1.35, 0.33), (0.38, 0.15)),
             ((0.65, 0.37), (0.03, 0.09))]


def pct(v, qs=(50, 90)):
    if len(v) == 0:
        return ["-"] * (len(qs) + 1)
    return [f"{np.percentile(v, q):.2f}" for q in qs] + [f"{max(v):.2f}"]


# ---- 2. 길 바꿈 ----
def changes(rows):
    out = []
    for r in rows:
        if r["verdict"] not in CHANGES:
            continue
        info = r["info"]
        b = info.get("blocked")
        out.append(dict(t=r["t"], where=r["new"][0], verdict=r["verdict"], text=info["text"],
                        blocked=b, new_len=info["new_len"], old_len=info["old_len"],
                        rest=info["rest"], new=r["new"]))
    # 왔다 갔다: 바꾼 뒤 10 s 안에 그 전 길(모든 점 0.20 m 안)로 다시 바꿈
    for i, c in enumerate(out):
        c["flip_back"] = any(
            0 < c["t"] - p["t"] <= FLIP_S and len(p["rest"]) >= 2
            and max(distance_to(p["rest"], q) for q in c["new"]) < SAME_M
            for p in out[:i])
    return out


# ---- 같음 판정 여유: 새 길과 지켜 둔 남은 길의 최대 거리 ----
def same_margin(rows):
    v = []
    prev = None
    for r in rows:
        if r["verdict"] == "same" and prev is not None:
            rest = prev[min(range(len(prev)), key=lambda i: math.dist(prev[i], r["new"][0])):]
            if len(rest) >= 2:
                v.append(max(distance_to(rest, p) for p in r["new"]))
        prev = r["out"]
    return v


# ---- 돌려준 길이 그 시각 격자에서 막힘 칸을 지나는 요청 ----
def out_blocked(d, rows):
    from keeper_replay import to_grid
    pts = []
    for r in rows:
        if r["grid_i"] < 0:
            continue
        found = check_route(to_grid(d["grid"][r["grid_i"]]).grid, r["out"])
        if isinstance(found, tuple):
            pts.append((r["t"], found))
    return pts


# ---- 3. 깜빡임 ----
def cell_xy(g, idx):
    my, mx = divmod(idx, g["w"])
    return g["ox"] + (mx + 0.5) * g["res"], g["oy"] + (my + 0.5) * g["res"]


def cells_near(g, pts, r_m):
    out = set()
    k = int(math.ceil(r_m / g["res"]))
    for x, y in pts:
        mx = math.floor((x - g["ox"]) / g["res"])
        my = math.floor((y - g["oy"]) / g["res"])
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                cx, cy = mx + dx, my + dy
                if 0 <= cx < g["w"] and 0 <= cy < g["h"] and (
                        r_m == 0 or math.dist(cell_xy(g, cy * g["w"] + cx), (x, y)) <= r_m):
                    out.add(cy * g["w"] + cx)
    return out


def flicker(d, rows, blocked_pts):
    g0 = d["grid"][0]
    assert all((g["w"], g["h"], g["ox"], g["oy"]) == (g0["w"], g0["h"], g0["ox"], g0["oy"])
               for g in d["grid"])
    t = np.array([g["t"] for g in d["grid"]])
    on = np.array([g["data"] >= 99 for g in d["grid"]])
    frac = on.mean(0)
    always = np.flatnonzero(frac == 1.0)
    flick = np.flatnonzero((frac > 0) & (frac < 1))
    # 칸마다 켜진 길이 · 꺼진 틈(bag 처음 · 끝에 걸친 것은 뺌)
    runs = {}
    for c in flick:
        s = on[:, c].astype(np.int8)
        edges = np.flatnonzero(np.diff(s)) + 1
        bounds = np.concatenate([[0], edges, [len(s)]])
        ons, offs = [], []
        for a, b in zip(bounds[:-1], bounds[1:], strict=True):
            if a == 0 or b == len(s):
                continue
            (ons if s[a] else offs).append(t[b] - t[a])
        runs[c] = (ons, offs)
    # 칸 묶음
    W = g0["w"]
    ay, ax = np.divmod(always, W)
    always_mask = np.zeros((g0["h"], W), bool)
    always_mask[ay, ax] = True
    k = int(round(WALL_EDGE_M / g0["res"]))
    pad = np.pad(always_mask, k)
    near_wall = np.zeros_like(always_mask)
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            near_wall |= pad[k + dy:k + dy + g0["h"], k + dx:k + dx + W]
    obst = set()
    for c in flick:
        x, y = cell_xy(g0, c)
        for (ox, oy), (sx, sy) in OBSTACLES:
            if abs(x - ox) <= sx / 2 + OBST_PAD_M and abs(y - oy) <= sy / 2 + OBST_PAD_M:
                obst.add(c)
    path_pts = [p for r in rows for p in r["new"]] + [p for r in rows for p in r["out"]]
    path = cells_near(g0, path_pts, 0.0)
    a_cells = cells_near(g0, [b[:2] for _, b in blocked_pts], NEAR_BLOCK_M)
    fl = set(flick.tolist())
    groups = {
        "전체 깜빡 칸": fl,
        "(a) 막힌 점 둘레 0.1 m": fl & a_cells,
        "(b) 장애물 둘레 0.15 m": fl & obst,
        "(c) 길(plan · plan_kept 점) 칸": fl & path,
        "벽 · 진열대 가장자리 3 cm": {c for c in fl if near_wall.flat[c]} - obst,
    }
    return t, len(always), groups, runs


def group_row(name, cells, runs, dt):
    ons = [x for c in cells for x in runs[c][0]]
    offs = [x for c in cells for x in runs[c][1]]
    one = sum(1 for x in ons if x <= dt * 1.5)
    share = f"{100 * one / len(ons):.0f} %" if ons else "-"
    return (f"| {name} | {len(cells)} | {len(ons)} | " + " | ".join(pct(ons)) + f" | {share} | "
            f"{len(offs)} | " + " | ".join(pct(offs)) + " |"), ons, offs


def main(src):
    pooled = defaultdict(lambda: ([], []))
    all_changes = []
    print("## 1. 재현 일치율 (끔 재생 = 8e95427a 규칙)\n")
    print("| bag | 로봇 | 길이 s | 요청 | 일치 | 판정 수 | 격자 수 | 격자 간격 p50 / p90 / max s |")
    print("|---|---|---|---|---|---|---|---|")
    per = {}
    for k in KEYS:
        with open(f"{src}/{k}.pkl", "rb") as f:
            d = pickle.load(f)
        rows = replay(d)
        per[k] = (d, rows)
        dur = max(d["grid"][-1]["t"], d["plan"][-1]["t"]) - d["t0"]
        dts = np.diff([g["t"] for g in d["grid"]])
        cnt = Counter(r["verdict"] for r in rows)
        print(f"| {k} | {d['ns']} | {dur:.0f} | {len(rows)} | {sum(r['match'] for r in rows)}"
              f" | {dict(cnt)} | {len(d['grid'])} | " + " / ".join(pct(dts)) + " |")

    # 요청 간격(구간 안, 5 s 넘는 틈은 구간 사이로 봄)과 hold_s 뒤 첫 요청까지 넘침
    gaps = []
    print("\n요청 간격(5 s 넘는 틈 뺌):\n")
    print("| bag | n | p50 | p90 | max |")
    print("|---|---|---|---|---|")
    for k in KEYS:
        v = np.diff([p["t"] for p in per[k][0]["plan"]])
        v = v[v < 5.0]
        gaps.append(v)
        print(f"| {k} | {len(v)} | " + " | ".join(pct(v)) + " |")
    print("\n막힘을 처음 본 요청 뒤 hold_s가 지난 첫 요청까지 넘침(요청 간격 그대로 이어 붙임, "
          "안전 기준 여유 1 s):\n")
    print("| hold_s | n | 넘침 p50 | p90 | max | 1 s 넘음 |")
    print("|---|---|---|---|---|---|")
    for hold in HOLDS:
        over = []
        for v in gaps:
            for i in range(len(v)):
                acc = np.cumsum(v[i:])
                j = np.searchsorted(acc, hold)
                if j < len(acc):
                    over.append(acc[j] - hold)
        print(f"| {hold:.1f} | {len(over)} | " + " | ".join(pct(over)) +
              f" | {sum(x > 1.0 for x in over)} |")

    print("\n## 2. 끔 상태 길 바꿈\n")
    print("| bag | 바꿈 | OFF | BLOCKED | SHORTER | SILENT | 왔다 갔다 |")
    print("|---|---|---|---|---|---|---|")
    for k in KEYS:
        d, rows = per[k]
        ch = changes(rows)
        all_changes += [(k, c) for c in ch]
        cnt = Counter(c["verdict"] for c in ch)
        print(f"| {k} | {len(ch)} | {cnt['off']} | {cnt['blocked']} | {cnt['shorter']} | "
              f"{cnt['silent']} | {sum(c['flip_back'] for c in ch)} |")
    print("\n바꿈마다:\n")
    print("| bag | 시각 s | 자리 | 판정 | 이유 | 새 길 m | 옛 남은 길 m | 왔다 갔다 |")
    print("|---|---|---|---|---|---|---|---|")
    for k, c in all_changes:
        print(f"| {k} | {c['t']:.1f} | ({c['where'][0]:.2f}, {c['where'][1]:.2f}) | {c['verdict']}"
              f" | {c['text']} | {c['new_len']:.2f} | {c['old_len']:.2f} | {c['flip_back']} |")
    print("\n자리별(0.2 m 격자, 칸 왼쪽 아래 모서리):\n")
    print("| 칸 | 바꿈 수 | 판정 |")
    print("|---|---|---|")
    cells = defaultdict(list)
    for _k, c in all_changes:
        x, y = c["where"]
        cells[(math.floor(x / CELL_M) * CELL_M, math.floor(y / CELL_M) * CELL_M)].append(c["verdict"])
    for (x, y), v in sorted(cells.items(), key=lambda kv: -len(kv[1])):
        print(f"| ({x:.1f}, {y:.1f}) | {len(v)} | {dict(Counter(v))} |")

    print("\n### 같음(SAME) 여유: 새 길 점과 지켜 둔 남은 길의 최대 거리 m (문턱 0.20)\n")
    print("| bag | n | p50 | p90 | max | 0.10 넘음 | 0.15 넘음 |")
    print("|---|---|---|---|---|---|---|")
    for k in KEYS:
        v = same_margin(per[k][1])
        print(f"| {k} | {len(v)} | " + " | ".join(pct(v)) +
              f" | {sum(x > 0.10 for x in v)} | {sum(x > 0.15 for x in v)} |")

    print("\n### 돌려준 길이 그 시각 격자에서 막힘 칸(99 이상)을 지난 요청\n")
    print("| bag | 요청 | 막힘 지남 | 첫 막힘 점(시각 s: 점 값) |")
    print("|---|---|---|---|")
    blocked = {}
    for k in KEYS:
        d, rows = per[k]
        bp = out_blocked(d, rows)
        # 실제 BLOCKED 판정 점도 (a)에 넣음
        bp += [(c["t"], c["blocked"]) for kk, c in all_changes if kk == k and c["blocked"]]
        blocked[k] = bp
        txt = "; ".join(f"{t:.1f}: ({b[0]:.2f}, {b[1]:.2f}) {b[2]}" for t, b in bp[:12])
        more = f" 외 {len(bp) - 12}" if len(bp) > 12 else ""
        print(f"| {k} | {len(rows)} | {len(bp)} | {txt}{more} |")

    print("\n## 3. 막힘 칸(99 이상) 깜빡임\n")
    print("켜짐 = 연속으로 99 이상인 시간(받은 시각 기준, 켜진 첫 격자 ~ 꺼진 첫 격자), "
          "꺼진 틈 = 꺼진 첫 격자 ~ 다시 켜진 첫 격자. bag 처음 · 끝에 걸친 구간은 뺌. "
          "늘 99 이상인 칸(정적 벽 · 진열대)은 뺌. 칸마다 구간을 모두 모음. "
          "'1격자' = 켜짐이 격자 간격 p50의 1.5배 이하인 비율.\n")
    hdr = ("| 묶음 | 칸 | 켜짐 n | 켜짐 p50 | p90 | max | 1격자 | 틈 n | 틈 p50 | p90 | max |\n"
           "|---|---|---|---|---|---|---|---|---|---|---|")
    for k in KEYS:
        d, rows = per[k]
        t, n_always, groups, runs = flicker(d, rows, blocked[k])
        dt = float(np.median(np.diff(t)))
        print(f"\n### {k} (늘 막힘 칸 {n_always}, 격자 간격 p50 {dt:.2f} s)\n")
        print(hdr)
        for name, cells in groups.items():
            line, ons, offs = group_row(name, cells, runs, dt)
            print(line)
            pooled[name][0].extend(ons)
            pooled[name][1].extend(offs)
    print("\n### 네 bag 합침\n")
    print("| 묶음 | 켜짐 n | 켜짐 p50 | p90 | max | 2.05 s 이하 | 3.05 s 이하 | 4.05 s 이하 "
          "| 틈 n | 틈 p10 | p50 | p90 | max | 틈 10 s 이하 | 20 s 이하 |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")

    def share(v, lim):
        return f"{100 * sum(x <= lim for x in v) / len(v):.0f} %" if v else "-"
    for name, (ons, offs) in pooled.items():
        print(f"| {name} | {len(ons)} | " + " | ".join(pct(ons)) + " | "
              + " | ".join(share(ons, x) for x in (2.05, 3.05, 4.05)) + f" | {len(offs)} | "
              + " | ".join(pct(offs, (10, 50, 90))) + " | "
              + " | ".join(share(offs, x) for x in (10.0, 20.0)) + " |")


if __name__ == "__main__":
    main(sys.argv[1])
