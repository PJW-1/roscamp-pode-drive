"""청소 혼자 판: 관제가 보낸 경로(계획)와 로봇이 보고한 자세(실제)를 실물 AMCL 지도 위에 겹쳐 그린다.

    python3 results/2026-12-03/cleaner_solo/path_overlay.py runs/fleet_1203_clean_r1.jsonl out.png

실제 자세는 pode_fsm이 관제에 보고한 map 자세(약 5 Hz)다. 줄마다(STOP으로 나뉜 goal은 합쳐서) 다음을 적는다.
- 옆 거리: 줄 시작점에 가장 가까이 간 보고부터, 줄 길이 10~95 % 구간에 든 보고만 계획 줄 선분에 대해 잰다.
- 3 cm 안 칸: 이어진 두 보고가 모두 계획 줄에서 3 cm 안이면 그 사이 1 cm 칸을 지난 것으로 센다.
- 끝까지 남은 거리: goal 결과 시각에 가장 가까운 보고 자세에서 줄 끝까지(줄 방향으로).
"""
import json
import math
import sys
from pathlib import Path

import matplotlib
import matplotlib.font_manager
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import re  # noqa: E402

# 한글 글꼴: 시스템 Noto Sans CJK(없으면 기본 글꼴)
for _f in sorted(Path("/usr/share/fonts").rglob("NotoSansCJK*.tt[cf]")):
    matplotlib.font_manager.fontManager.addfont(str(_f))
    plt.rcParams["font.family"] = matplotlib.font_manager.FontProperties(fname=str(_f)).get_name()
    break
import numpy as np  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
MAP = REPO / "tools/real_pode/maps/arena_v7_fine.yaml"
# 계획 줄 좌표(헤드리스로 뽑은 v7 청소 줄)
LINES = Path(__file__).with_name("lines_and_box.txt")


def load_map():
    meta = {}
    for line in MAP.read_text().splitlines():
        if ":" in line and not line.lstrip().startswith("#"):
            k, v = line.split(":", 1)
            meta[k.strip()] = v.strip()
    res = float(meta["resolution"])
    ox, oy = [float(v) for v in meta["origin"].strip("[]").split(",")[:2]]
    raw = (MAP.parent / meta["image"]).read_bytes()
    # P5 pgm: 머리말 셋(형식, 크기, 최대값) 뒤가 화소
    parts, i = [], 0
    while len(parts) < 4:
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b"#":
            i = raw.index(b"\n", i) + 1
            continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        parts.append(raw[i:j])
        i = j
    w, h = int(parts[1]), int(parts[2])
    img = np.frombuffer(raw[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)
    return img, res, ox, oy


def load_lines():
    out = {}
    pat = re.compile(r"line +(\d+): \(([\d.]+), ([\d.]+)\) -> \(([\d.]+), ([\d.]+)\)")
    for m in pat.finditer(LINES.read_text()):
        out[int(m.group(1))] = ((float(m.group(2)), float(m.group(3))), (float(m.group(4)), float(m.group(5))))
    return out


def along_t(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    return ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)


def seg_gap(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.dist(p, (ax + t * dx, ay + t * dy))


def path_gap(p, pts):
    return min(seg_gap(p, a, b) for a, b in zip(pts, pts[1:]))


def main(src, out):
    rows = [json.loads(line) for line in open(src, encoding="utf-8") if line.strip()]
    rows = [r for r in rows if "t" in r]
    goals, poses, results, stop_at, events = {}, [], {}, [], []
    board = None
    for r in rows:
        if r.get("out") in ("MoveCmd", "RetreatCmd"):
            pts = [(p[0], p[1]) for p in r.get("path") or []]
            if r.get("out") == "MoveCmd" and not pts:
                pts = [(r["x"], r["y"])]
            goals[r["goal_id"]] = {"t": r["t"], "kind": r["out"], "target": r.get("target_id", "P-1"),
                                   "pts": pts}
        elif r.get("in") == "on_robot_state":
            poses.append((r["t"], r["args"][1], r["args"][2], r["args"][4]))
        elif r.get("in") == "on_move_result":
            results[r["args"][1]] = (r["t"], r["args"][2], r["args"][3])
        elif r.get("in") == "on_order_board":
            # 판 스위치는 1 Hz로 다시 내므로 바뀐 때만 센다
            if r["args"][0] == "STOP" and board != "STOP":
                stop_at.append(r["t"])
            board = r["args"][0]
        elif r.get("out") == "EventOut" and r["code"] in ("CLEAN_LAP_START", "CLEAN_LAPS_END"):
            events.append((r["t"], r["code"]))
    t0 = next(t for t, c in events if c == "CLEAN_LAP_START")
    t1 = next(t for t, c in events if c == "CLEAN_LAPS_END")
    track = [(t, x, y) for t, x, y, _ in poses if t0 - 1 <= t <= t1 + 1]

    img, res, ox, oy = load_map()
    h, w = img.shape
    fig, ax = plt.subplots(figsize=(12, 7), dpi=130)
    ax.imshow(img, cmap="gray", origin="upper", extent=(ox, ox + w * res, oy, oy + h * res), vmin=0, vmax=255)

    # 계획: 줄 다리(파랑), 그 밖의 다리(나가기, 돌아오기, 후진: 회색)
    plan_lines = load_lines()
    for n, (a, b) in plan_lines.items():
        ax.annotate("", b, a, arrowprops={"arrowstyle": "-|>", "color": "#1f6fd1", "lw": 2.4, "alpha": 0.55},
                    zorder=3)
        ax.text(a[0] - 0.035, a[1] + 0.012, str(n), color="#1f6fd1", fontsize=8, zorder=5)
    per_line, others = {}, []
    for gid in sorted(goals):
        g = goals[gid]
        pts = g["pts"]
        line = g["target"].startswith("clean_line")
        if len(pts) >= 2:
            xs, ys = zip(*pts)
            ax.plot(xs, ys, ":", color="#7a7a7a", lw=1.0, zorder=3)
        end = results.get(gid)
        if end is None or len(pts) < 2:
            continue
        win = [(t, (x, y)) for t, x, y in track if g["t"] <= t <= end[0]]
        if not win:
            continue
        result = end[2] or ("ok" if end[1] else "fail")
        if not line:
            gaps = [path_gap(q, pts) for _, q in win]
            others.append((gid, g["target"], result, len(win), float(np.mean(gaps)), float(np.max(gaps))))
            continue
        n = int(g["target"].rsplit("_", 1)[1])
        a, b = plan_lines[n]
        L = math.dist(a, b)
        nb = max(1, math.ceil(L * 100 - 1e-6))  # 소수 오차로 한 칸 더 생기지 않게
        rec = per_line.setdefault(n, {"gaps": [], "bins": set(), "end": None, "goals": [], "L": L, "nb": nb})
        rec["goals"].append(f"{gid}:{result}")
        # 옆 거리: 줄 시작점에 가장 가까이 간 보고부터, 줄 길이 10~95 % 구간만(줄 사이 이동과 들어서는 회전은 뺀다)
        start = min(range(len(win)), key=lambda i: math.dist(win[i][1], a))
        rec["gaps"] += [seg_gap(q, a, b) for _, q in win[start:] if 0.10 <= along_t(q, a, b) <= 0.95]
        # 3 cm 안: 이어진 두 보고가 모두 3 cm 안이면 그 사이 1 cm 칸을 지난 것으로 센다
        inside = [(along_t(q, a, b), seg_gap(q, a, b) <= 0.03) for _, q in win]

        def cell(u):
            return min(nb - 1, max(0, int(u * L * 100)))
        for (u, ok), (v, ok2) in zip(inside, inside[1:]):
            if ok and ok2:
                lo, hi = sorted((u, v))
                if hi >= 0 and lo <= 1:
                    rec["bins"].update(range(cell(lo), cell(hi) + 1))
        rec["bins"].update(cell(u) for u, ok in inside if ok and 0 <= u <= 1)
        # 줄 끝: 결과 시각에 가장 가까운 보고 자세에서 줄 끝까지 남은 거리
        if result == "ok":
            q = min(win, key=lambda w: abs(w[0] - end[0]))[1]
            rec["end"] = (1 - along_t(q, a, b)) * L

    # 실제 궤적(빨강)
    xs = [x for _, x, _ in track]
    ys = [y for _, _, y in track]
    ax.plot(xs, ys, "-", color="#d62728", lw=1.4, zorder=4)
    for ts in stop_at:
        near = min(track, key=lambda p: abs(p[0] - ts - 0.3)) if track else None
        if near and t0 <= ts <= t1:
            ax.plot(near[1], near[2], "s", color="#ff9900", ms=9, zorder=6)
            ax.annotate("STOP 시험", (near[1], near[2]), (near[1] + 0.05, near[2] + 0.06), fontsize=9,
                        color="#ff9900", arrowprops={"arrowstyle": "->", "color": "#ff9900"})
    ax.plot(0.12, 0.10, "o", color="#2ca02c", ms=9, zorder=6)
    ax.annotate("집 P-1", (0.12, 0.10), (0.18, 0.02), fontsize=9, color="#2ca02c")
    ax.plot([], [], "-", color="#1f6fd1", lw=2.4, alpha=0.55, label="계획: 청소 줄 14개(번호, 화살표 = 방향)")
    ax.plot([], [], ":", color="#7a7a7a", label="관제가 보낸 경로 전체(줄 사이 이동 · 돌아오기 · 후진 포함)")
    ax.plot([], [], "-", color="#d62728", label="실제: 로봇 보고 자세(AMCL, 약 5 Hz)")
    ax.set_xlim(-0.05, 2.03)
    ax.set_ylim(-0.05, 1.03)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    means = [np.mean(r["gaps"]) for r in per_line.values() if r["gaps"]]
    top = max((max(r["gaps"]) for r in per_line.values() if r["gaps"]), default=0.0)
    title = (f"청소 실물 판 1 (pode2, 12-03): 14/14줄, {t1 - t0:.1f} s(STOP 포함)"
             + (f"\n줄 위(길이 10~95 %)에서 계획 줄과의 옆 거리: 줄별 평균의 평균 {np.mean(means) * 100:.1f} cm"
                f" · 최대 {top * 100:.1f} cm" if means else ""))
    ax.set_title(title, fontsize=11)
    ax.legend(loc="upper right", fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(out)
    print(f"saved {out}")
    print("줄 | goal:결과 | 옆 거리 자세 수 | 평균 cm | 최대 cm | 3 cm 안으로 지난 칸 cm / 줄 길이 (첫~끝 cm)"
          " | 끝까지 남은 cm")
    for n in sorted(per_line):
        r = per_line[n]
        cov = (f"{len(r['bins'])} / {r['nb']} ({min(r['bins'])}~{max(r['bins']) + 1})" if r["bins"]
               else f"0 / {r['nb']}")
        gm = f"{np.mean(r['gaps']) * 100:.1f} | {max(r['gaps']) * 100:.1f}" if r["gaps"] else "- | -"
        left = f"{r['end'] * 100:.1f}" if r["end"] is not None else "-"
        print(f"{n} | {' '.join(r['goals'])} | {len(r['gaps'])} | {gm} | {cov} | {left}")
    print()
    print("goal | 목표 | 결과 | 자세 수 | 보낸 경로와의 거리 평균 cm | 최대 cm")
    for r in others:
        print(f"{r[0]} | {r[1]} | {r[2]} | {r[3]} | {r[4] * 100:.1f} | {r[5] * 100:.1f}")

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
