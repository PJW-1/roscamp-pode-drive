"""두 정책을 같은 갇힌 자세에서 동시에 출발시켜 비교하는 영상 (왼쪽, 오른쪽). GPU 를 쓰지 않는다.

play.py 가 남긴 자세 기록 (rollouts.npz 의 pose) 을 위에서 본 그림으로 다시 그린 것이다. Isaac 카메라 영상이 아니다.
끝나면 멈춰서 결과를 크게 적고, 스친 곳을 확대한다. 마지막 장에 처음 보는 자세 전체의 결과를 적는다.

  python compare_video.py --left <기존 폴더> --right <새 폴더> --all_left <기존 전체 평가> --all_right <새 전체 평가> \
      [--all_other <다른 seed 전체 평가>] --out <영상.mp4> [--still <폴더>]
"""

import argparse
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))

import arena_spec as arena  # noqa: E402
import stuck_spec as ss  # noqa: E402
import task_spec as ts  # noqa: E402

W, H, SS, FPS = 1920, 1080, 2, 20  # 제어 주기와 같은 20 fps: 한 장이 한 스텝, 실제 속도
ZOOM_S, HOLD_S, INTRO_S, TABLE_S = 0.6, 2.0, 6.0, 14.0
FX, FY, GRAZE_M = arena.ArenaSpec().footprint_x, arena.ArenaSpec().footprint_y, arena.ArenaSpec().graze_m
GOAL_M = ts.SPEC.success_radius
START = {"shelf": "진열대 옆", "box": "상자 옆", "keepout": "금지 구역 안"}
N_WALLS, N_SHELVES = 4, 3  # raw.boxes 의 차례: 벽 넷, 진열대 셋, 칸막이

INK, SOFT, PAPER, CARD = "#1b2430", "#5f6b7a", "#f4f5f7", "#ffffff"
FLOOR, WALL, SHELF, BOX, ZONE = "#e9ecf0", "#8a94a3", "#b08a5a", "#6d5bd0", "#f6d9a8"
PATH, BAD, GOOD, GOAL = "#1f6fd6", "#c62828", "#1b7f3b", "#1b7f3b"


# ---- 기록 읽기와 거리 ----
def rects_of(z, route: int) -> np.ndarray:
    """그 경로의 벽, 진열대, 칸막이, 상자 (B, 4)."""
    xy, h = z["obstacle_xy"][route], 0.5 * z["obstacle_sizes"][:, None]
    boxes = np.concatenate((xy - h, xy + h), -1)
    return np.concatenate((z["boxes"], boxes[~np.isnan(xy[:, 0])]))


def rect_name(i: int, n_static: int) -> str:
    if i >= n_static:
        return "상자"
    return "벽" if i < N_WALLS else ("진열대" if i < N_WALLS + N_SHELVES else "칸막이")


def footprint(pose) -> np.ndarray:
    """몸 네 모서리 (4, 2): 앞왼쪽, 앞오른쪽, 뒤오른쪽, 뒤왼쪽."""
    c, s = np.cos(pose[2]), np.sin(pose[2])
    body = np.array([(FX[1], FY[1]), (FX[1], FY[0]), (FX[0], FY[0]), (FX[0], FY[1])])
    return body @ np.array([(c, s), (-s, c)]) + np.asarray(pose[:2])


def nearest(pose, rects) -> tuple[float, np.ndarray, np.ndarray, int]:
    """몸과 가장 가까운 물체: (틈 m, 몸 위의 점, 물체 위의 점, 물체 번호). 겹치지 않았을 때 맞다."""
    body, best = footprint(pose), (np.inf, None, None, -1)
    c, s = np.cos(pose[2]), np.sin(pose[2])
    rot = np.array([(c, s), (-s, c)])  # 몸 좌표 -> 바닥 좌표 (행 벡터)
    for i, (x0, y0, x1, y1) in enumerate(rects):
        on = np.clip(body, (x0, y0), (x1, y1))  # 몸 모서리에서 물체까지
        corners = np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
        local = np.clip((corners - pose[:2]) @ rot.T, (FX[0], FY[0]), (FX[1], FY[1]))
        back = local @ rot + pose[:2]  # 물체 모서리에서 몸까지
        for a, b in ((body, on), (back, corners)):
            d = np.linalg.norm(a - b, axis=1)
            k = int(d.argmin())
            if d[k] < best[0]:
                best = (float(d[k]), a[k], b[k], i)
    return best


def load(folder: str) -> list[dict]:
    """에피소드마다 자세 (T + 1, 3), 결과, 물체. 로봇 1대로 돌린 기록만 읽는다."""
    z = np.load(os.path.join(folder, "rollouts.npz"))
    e = np.load(os.path.join(folder, "episodes.npz"))
    if "pose" not in z.files:
        raise SystemExit(f"{folder}: no pose in rollouts.npz, run play.py again")
    if z["pose"].shape[1] != 1 or abs(float(z["dt"]) * FPS - 1) > 1e-6:
        raise SystemExit(f"{folder}: needs one env and {1 / FPS} s steps")
    with open(os.path.join(folder, "eval.json"), encoding="utf-8") as f:
        report = json.load(f)
    hits, n_graze = e["code"] == 1, report["collisions_graze_only"]
    if "graze" in e.files:
        grazes = e["graze"].astype(bool)
    elif n_graze in (0, int(hits.sum())):  # 앞 기록에는 합계만 있다: 모두 스침이거나 하나도 아닐 때만 나눌 수 있다
        grazes = hits & (n_graze > 0)
    else:
        raise SystemExit(f"{folder}: {n_graze} of {int(hits.sum())} collisions are grazes, run play.py again to know which")
    out, begin, at = [], 0, z["first_pose"][0]
    for k, end in enumerate(np.flatnonzero(z["done"][:, 0])):
        route = int(z["route"][end, 0])
        poses = np.concatenate((at[None], z["pose"][begin : end + 1, 0])).astype(float)
        rects = rects_of(z, route)
        gap, on_body, on_rect, i = nearest(poses[-1], rects)
        code = str(e["keys"][int(e["code"][k])])
        name = rect_name(i, len(z["boxes"]))
        if code == "collision":
            hit = str(e["hit_kinds"][int(e["hit_kind"][k])])
            if grazes[k] and gap > GRAZE_M + 5e-4:
                raise SystemExit(f"{folder} episode {k}: graze, but the last pose is {gap * 1000:.1f} mm away")
            if (hit == "box") != (name == "상자"):
                raise SystemExit(f"{folder} episode {k}: hit {hit}, but the nearest is {name}")
        out.append(dict(row=int(e["stuck_row"][k]), kind=ss.KINDS[int(e["stuck_kind"][k])], code=code, graze=bool(grazes[k]),
                        poses=poses, rects=rects, n_static=len(z["boxes"]), goal=z["path"][route][z["npts"][route] - 1],
                        gap=gap, on_body=on_body, on_rect=on_rect, name=name, seconds=len(poses[1:]) / FPS))
        begin, at = end + 1, z["next_pose"][end, 0]
    return out


def totals(left: str, right: str, other: str = "") -> dict:
    """처음 보는 자세 전체의 결과. 두 평가의 자세 번호가 같아야 한다."""
    def read(folder):
        e = np.load(os.path.join(folder, "episodes.npz"))
        order = np.argsort(e["stuck_row"])
        return e["stuck_row"][order], e["code"][order], e["stuck_kind"][order]

    (rows, a, kind), (rows_b, b, _) = read(left), read(right)
    if not np.array_equal(rows, rows_b) or len(np.unique(rows)) != len(rows):
        raise SystemExit("the two evaluations do not hold the same poses once each")
    out = dict(n=len(rows), left=np.bincount(a, minlength=4), right=np.bincount(b, minlength=4),
               kinds=[(START[k], int((kind == i).sum()), float((a[kind == i] == 0).mean()), float((b[kind == i] == 0).mean()))
                      for i, k in enumerate(ss.KINDS)],
               only_right=int(((a != 0) & (b == 0)).sum()), only_left=int(((a == 0) & (b != 0)).sum()), other=None, pool=None)
    if other:
        rows_c, c, _ = read(other)
        if not np.array_equal(rows, rows_c):
            raise SystemExit("the other seed holds other poses")
        out["other"] = float((c == 0).mean())
        out["pool"] = rows[(a == 1) & (b == 0) & (c == 0)]
    return out


# ---- 그리기 ----
class Pen:
    """SS 배로 그리고 마지막에 줄이는 그림판. 좌표는 줄인 뒤의 px."""

    fonts = {}

    def __init__(self, size=(W, H), color=PAPER):
        from PIL import Image, ImageDraw

        self.im = Image.new("RGB", (size[0] * SS, size[1] * SS), color)
        self.d = ImageDraw.Draw(self.im)

    @classmethod
    def font(cls, size, bold=False):
        from PIL import ImageFont

        key = (size, bold)
        if key not in cls.fonts:
            cls.fonts[key] = ImageFont.truetype(f"C:/Windows/Fonts/{'malgunbd' if bold else 'malgun'}.ttf", size * SS)
        return cls.fonts[key]

    def text(self, xy, s, size, color=INK, bold=False, anchor="la"):
        self.d.text((xy[0] * SS, xy[1] * SS), s, font=self.font(size, bold), fill=color, anchor=anchor)

    def box(self, r, fill=None, outline=None, width=1, radius=0):
        r = [v * SS for v in r]
        self.d.rounded_rectangle(r, radius * SS, fill=fill, outline=outline, width=int(width * SS))

    def line(self, pts, color, width):
        self.d.line([(x * SS, y * SS) for x, y in pts], fill=color, width=max(1, int(width * SS)), joint="curve")

    def poly(self, pts, fill=None, outline=None, width=1):
        self.d.polygon([(x * SS, y * SS) for x, y in pts], fill=fill, outline=outline, width=int(width * SS))

    def ring(self, c, r, fill=None, outline=None, width=1):
        self.d.ellipse([(c[0] - r) * SS, (c[1] - r) * SS, (c[0] + r) * SS, (c[1] + r) * SS], fill=fill, outline=outline,
                       width=int(width * SS))

    def done(self):
        return self.im.reduce(SS)


class View:
    """바닥 좌표를 px 로: 가운데 (cx, cy) 를 그림판 한가운데에 두고 1 m 를 scale px 로."""

    def __init__(self, size, center, scale):
        self.size, self.center, self.scale = size, center, scale

    def __call__(self, p):
        return (self.size[0] / 2 + (p[0] - self.center[0]) * self.scale, self.size[1] / 2 - (p[1] - self.center[1]) * self.scale)


def draw_floor(pen: Pen, v: View, ep: dict, zones, names: bool) -> None:
    a, b = v((0, 0.98)), v((1.98, 0))
    pen.box((*a, *b), fill=FLOOR)
    for x0, y0, x1, y1 in zones:  # 금지 구역 칸
        pen.box((*v((x0, y1)), *v((x1, y0))), fill=ZONE)
    for i, (x0, y0, x1, y1) in enumerate(ep["rects"]):
        color = {"벽": WALL, "상자": BOX}.get(rect_name(i, ep["n_static"]), SHELF)
        p, q = v((x0, y1)), v((x1, y0))
        pen.box((*p, *q), fill=color)
        if names and color == SHELF and x1 - x0 > 0.1:
            pen.text(((p[0] + q[0]) / 2, (p[1] + q[1]) / 2), "진열대", 13, "#ffffff", anchor="mm")
        if names and color == BOX:
            pen.text(((p[0] + q[0]) / 2, (p[1] + q[1]) / 2), "상자", 15, "#ffffff", True, "mm")


def draw_robot(pen: Pen, v: View, pose, width=1.5, ghost=False) -> None:
    body = [v(p) for p in footprint(pose)]
    if ghost:
        pen.poly(body, outline=SOFT, width=width)
        return
    pen.poly(body, fill="#263445", outline="#0d141d", width=width)
    c, s = np.cos(pose[2]), np.sin(pose[2])
    tip = [(0.033, 0.0), (0.006, 0.026), (0.006, -0.026)]  # 앞을 가리키는 세모
    pen.poly([v((pose[0] + c * x - s * y, pose[1] + s * x + c * y)) for x, y in tip], fill="#ffd54a")


def draw_run(pen: Pen, v: View, ep: dict, i: int, big: bool) -> None:
    """목표, 지나온 길, 출발 자리, 지금 로봇."""
    g, r = v(ep["goal"]), GOAL_M * v.scale
    pen.ring(g, r, fill="#cfe9d6", outline=GOAL, width=2.5)
    pen.text((g[0], g[1]), "목표", 15 if not big else 20, GOAL, True, "mm")
    path = [v(p) for p in ep["poses"][: i + 1]]
    draw_robot(pen, v, ep["poses"][0], 1.5, ghost=True)
    if len(path) > 1:
        pen.line(path, PATH, 3.5 if not big else 5)
    draw_robot(pen, v, ep["poses"][i])


def closeup(size, ep: dict, i: int, zones, zoom: float) -> "Pen":
    """로봇 둘레를 크게. 스치면 zoom (0 ~ 1) 만큼 그 자리로 더 들어간다."""
    pen = Pen(size, WALL)
    here = ep["poses"][i]
    c, s = np.cos(here[2]), np.sin(here[2])
    mid = np.array([here[0] + c * (FX[0] + FX[1]) / 2, here[1] + s * (FX[0] + FX[1]) / 2])
    k = zoom * zoom * (3 - 2 * zoom)
    spot = (ep["on_body"] + ep["on_rect"]) / 2
    wide = 0.30 * (0.05 / 0.30) ** k  # m: 화면 너비가 30 cm 에서 5 cm 로
    v = View(size, mid + (spot - mid) * (1 - (wide - 0.05) / 0.25), size[0] / wide)
    draw_floor(pen, v, ep, zones, names=False)
    draw_run(pen, v, ep, i, big=True)
    if zoom >= 1:
        a, b = v(ep["on_body"]), v(ep["on_rect"])
        pen.line([a, b], BAD, 5)
        for p in (a, b):
            pen.ring(p, 6, fill=BAD)
        pen.box((size[0] / 2 - 104, 14, size[0] / 2 + 104, 62), fill="#ffffff", outline=BAD, width=2, radius=8)
        pen.text((size[0] / 2, 38), f"틈 {ep['gap'] * 1000:.1f} mm", 27, BAD, True, "mm")
        way = np.subtract(a, b) / max(np.hypot(*np.subtract(a, b)), 1e-9)  # 물체에서 로봇 쪽
        for at, name, color in ((np.add(a, way * 70), "로봇", "#ffffff"), (np.subtract(b, way * 55), ep["name"], "#ffffff")):
            pen.text((min(max(at[0], 50), size[0] - 50), min(max(at[1], 90), size[1] - 30)), name, 24, color, True, "mm")
    return pen


def score(pairs) -> tuple[int, int]:
    """보여 준 장면에서 왼쪽과 오른쪽이 도착한 수."""
    return tuple(sum(pair[side]["code"] == "success" for pair in pairs) for side in (0, 1))


def lines_of(ep: dict) -> tuple[str, str, list[str]]:
    """끝난 뒤의 (큰 글씨, 색, 설명 줄)."""
    t = f"{ep['seconds']:.2f}초 만에"
    if ep["code"] == "success":
        return "도착", GOOD, [t, f"목표 {GOAL_M * 100:.0f} cm 안에 들어옴"]
    if ep["code"] == "collision":
        if ep["graze"]:
            return "스침", BAD, [t, f"{ep['name']}에 {GRAZE_M * 1000:.0f} mm 안으로 다가가 실패"]
        return "부딪힘", BAD, [t, f"{ep['name']}에 닿아 실패"]
    return {"timeout": "시간 초과", "oob": "벗어남"}[ep["code"]], BAD, [t, "목표에 가지 못함"]


def scene_frame(pair, titles, number: int, count: int, step: int, zones, cache) -> "object":
    """한 장. step: 출발 뒤 지난 스텝 수 (둘 다 끝난 뒤에도 늘어난다)."""
    from PIL import Image

    pen = Pen()
    last = max(len(ep["poses"]) - 1 for ep in pair)
    pen.box((0, 0, W, 84), fill=INK)
    pen.text((30, 42), f"장면 {number}/{count}", 30, "#b9c4d3", True, "lm")
    pen.text((190, 42), f"{START[pair[0]['kind']]}에서 출발", 40, "#ffffff", True, "lm")
    pen.text((W - 30, 42), f"지난 시간 {min(step, last) / FPS:.2f}초", 40, "#ffffff", True, "rm")
    size, small = (930, 505), (452, 340)
    for side, (ep, title) in enumerate(zip(pair, titles, strict=True)):
        x, end = 20 + side * 950, len(ep["poses"]) - 1
        i, over = min(step, end), step >= end
        word, color, notes = lines_of(ep)
        pen.text((x + 4, 114), title, 30, INK, True, "lm")
        v = View(size, (0.99, 0.49), 447.0)
        if side not in cache:
            floor = Pen(size, WALL)
            draw_floor(floor, v, ep, zones, names=True)
            cache[side] = floor.im
        top = Pen(size)
        top.im.paste(cache[side])
        draw_run(top, v, ep, i, big=False)
        if over and ep["code"] == "collision":
            top.ring(v(ep["on_rect"]), 26, outline=BAD, width=5)
        pen.im.paste(top.im, (x * SS, 142 * SS))
        if over:
            pen.box((x, 142, x + size[0], 142 + size[1]), outline=color, width=6)
        zoom = min(1.0, (step - end) / (ZOOM_S * FPS)) if over and ep["code"] == "collision" else 0.0
        near = closeup(small, ep, i, zones, zoom)
        pen.im.paste(near.im, (x * SS, 668 * SS))
        pen.box((x, 668, x + small[0], 668 + small[1]), outline=color if over else SOFT, width=4)
        rx, ry = x + small[0] + 18, 668
        pen.box((rx, ry, x + size[0], ry + small[1]), fill=color if over else CARD, outline=color if over else "#cfd5dd", width=2, radius=10)
        cx = (rx + x + size[0]) / 2
        if over:
            pen.text((cx, ry + 118), word, 118 if len(word) < 4 else 84, "#ffffff", True, "mm")
            pen.text((cx, ry + 232), notes[0], 34, "#ffffff", True, "mm")
            pen.text((cx, ry + 284), notes[1], 27 if len(notes[1]) < 20 else 23, "#ffffff", False, "mm")
        else:
            gap = nearest(ep["poses"][i], ep["rects"])
            pen.text((cx, ry + 70), "달리는 중", 34, SOFT, True, "mm")
            pen.text((cx, ry + 160), f"{gap[0] * 1000:.0f} mm", 76, BAD if gap[0] < 0.015 else INK, True, "mm")
            pen.text((cx, ry + 240), f"가장 가까운 물체까지 ({rect_name(gap[3], ep['n_static'])})", 25, SOFT, False, "mm")
    pen.box((30, 1032, 60, 1056), fill=ZONE)
    pen.text((70, 1044), "금지 구역", 22, SOFT, False, "lm")
    pen.line([(195, 1044), (235, 1044)], PATH, 5)
    pen.text((245, 1044), "지나온 길", 22, SOFT, False, "lm")
    pen.box((372, 1034, 402, 1054), outline=SOFT, width=2)
    pen.text((412, 1044), "출발 자리", 22, SOFT, False, "lm")
    pen.poly([(538, 1056), (562, 1056), (550, 1034)], fill="#ffd54a", outline=SOFT, width=1)
    pen.text((572, 1044), "로봇의 앞", 22, SOFT, False, "lm")
    pen.text((W - 30, 1044), f"스침: 몸이 물체에 {GRAZE_M * 1000:.0f} mm 안으로 다가간 것. 여기서 실패로 끝난다 · 실제 속도", 22, SOFT, False, "rm")
    out = pen.done()
    assert isinstance(out, Image.Image)
    return out


def intro_frame(titles, count: int):
    pen = Pen()
    pen.box((0, 0, W, 84), fill=INK)
    pen.text((30, 42), "막힘 탈출: 배우기 전과 후", 40, "#ffffff", True, "lm")
    rows = [("왼쪽", titles[0]), ("오른쪽", titles[1]),
            ("출발", f"갇힌 자세 {count}개에서 두 정책이 동시에 출발한다"),
            ("도착", f"목표 {GOAL_M * 100:.0f} cm 안에 들어오면 성공"),
            ("스침", f"몸이 벽 · 진열대 · 상자에 {GRAZE_M * 1000:.0f} mm 안으로 다가가면 실패")]
    for k, (a, b) in enumerate(rows):
        y = 230 + k * 120
        pen.text((230, y), a, 46, {"도착": GOOD, "스침": BAD}.get(a, INK), True, "lm")
        pen.text((440, y), b, 40, INK, False, "lm")
    pen.text((230, 900), "Isaac Lab 시뮬레이션에 저장된 자리와 방향을 위에서 본 그림으로 다시 그렸다. 카메라 영상이 아니다.", 28, SOFT, False, "lm")
    return pen.done()


def table_frame(t: dict, titles, rows, shown):
    pen, n = Pen(), t["n"]
    pen.box((0, 0, W, 84), fill=INK)
    pen.text((30, 42), f"처음 보는 갇힌 자세 {n}개 전체의 결과", 40, "#ffffff", True, "lm")
    cols = (90, 960, 1500)

    def line(y, cells, size=34, colors=(INK, INK, INK), bold=(False, True, True)):
        for x, c, k, b in zip(cols, cells, colors, bold, strict=True):
            pen.text((x, y), c, size, k, b, "lm" if x == cols[0] else "mm")

    line(140, ("", *titles), 30)
    pen.line([(80, 172), (W - 80, 172)], SOFT, 2)
    names = (("도착", 0, GOOD), ("스치거나 부딪힘", 1, BAD), ("시간 초과", 3, INK))
    for k, (name, i, color) in enumerate(names):
        line(218 + k * 66, (name, *(f"{t[s][i]}개 ({t[s][i] / n * 100:.1f} %)" for s in ("left", "right"))), 40, (color,) * 3, (True,) * 3)
    pen.line([(80, 398), (W - 80, 398)], SOFT, 2)
    line(438, ("출발 상황별 도착 비율", "", ""), 28, (SOFT,) * 3)
    for k, (name, m, a, b) in enumerate(t["kinds"]):
        line(492 + k * 54, (f"{name} ({m}개)", f"{a * 100:.1f} %", f"{b * 100:.1f} %"), 34)
    pen.box((80, 660, W - 80, 846), fill="#fff4dc", outline="#d99a1c", width=3, radius=12)
    one, two = (name.split(" (")[0] for name in titles)
    pick = f"영상의 세 자세({', '.join(map(str, rows))}번)는 차이가 나는 것을 골랐다. 그래서 영상의 {shown[0]} 대 {shown[1]}은 평소 실력이 아니다."
    pool = "" if t["pool"] is None else f"{one}은 스치거나 부딪히고 {two}은 두 번 학습한 것이 모두 도착한 {len(t['pool'])}개 가운데서 뽑았다. "
    pen.text((110, 705), pick, 31, INK, True, "lm")
    pen.text((110, 755), pool + "실력은 위의 전체 결과로 본다.", 28, INK, False, "lm")
    pen.text((110, 805), f"{one}만 도착한 자세도 {t['only_left']}개 있다 ({two}만 도착한 자세는 {t['only_right']}개).", 28, INK, False, "lm")
    notes = [] if t["other"] is None else [f"{two}을 같은 설정으로 한 번 더 학습한 것은 {t['other'] * 100:.1f} % 도착했다."]
    notes += ["이 자세들에는 사람과 다른 로봇이 없다. 모두 시뮬레이션 결과이고 실물 로봇으로는 아직 해 보지 않았다."]
    for k, s in enumerate(notes):
        pen.text((90, 900 + k * 50), s, 28, SOFT, False, "lm")
    return pen.done()


def zone_rects() -> list[tuple]:
    """금지 구역 칸을 가로로 이은 사각형들. 진열대와 벽은 나중에 위에 그린다."""
    k, m, out = ss.keepout_map(arena.load_site()), ss.MASK_M, []
    for j, row in enumerate(k.closed):
        edge = np.flatnonzero(np.diff(np.concatenate(([0], row.astype(int), [0]))))
        out += [(a * m, j * m, b * m, (j + 1) * m) for a, b in zip(edge[::2], edge[1::2], strict=True)]
    return out


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("left", "right", "all_left", "all_right", "out"):
        p.add_argument(f"--{name}", required=True)
    p.add_argument("--all_other", default="")
    p.add_argument("--titles", default="기존 정책,E1 (막힘 탈출을 배운 정책)")
    p.add_argument("--still", default="", help="장면마다 몇 장을 PNG 로도 남길 폴더")
    a = p.parse_args()
    titles, zones = a.titles.split(","), zone_rects()
    pairs = list(zip(load(a.left), load(a.right), strict=True))
    for x, y in pairs:
        if x["row"] != y["row"] or np.abs(x["poses"][0] - y["poses"][0]).max() > 1e-3:
            raise SystemExit(f"rows {x['row']} and {y['row']} do not start from the same pose")
    t = totals(a.all_left, a.all_right, a.all_other)
    rows = [x["row"] for x, _ in pairs]
    if t["pool"] is not None and not set(rows) <= set(t["pool"].tolist()):
        raise SystemExit("a shown pose is not one of the poses the last card talks about")
    enc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
                            "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-threads", "2", "-pix_fmt", "yuv420p",
                            "-movflags", "+faststart", a.out], stdin=subprocess.PIPE)
    total = 0

    def put(im, n=1, name=""):
        nonlocal total
        data = im.tobytes()
        for _ in range(n):
            enc.stdin.write(data)
        total += n
        if a.still and name:
            os.makedirs(a.still, exist_ok=True)
            im.save(os.path.join(a.still, name + ".png"))

    put(intro_frame(titles, len(pairs)), round(INTRO_S * FPS), "0_intro")
    for k, pair in enumerate(pairs, 1):
        cache, last = {}, max(len(ep["poses"]) - 1 for ep in pair)
        first = min(len(ep["poses"]) - 1 for ep in pair)
        put(scene_frame(pair, titles, k, len(pairs), 0, zones, cache), round(FPS * 1.0), f"{k}_a_start")  # 출발 전에 1초 보여 준다
        settle = last + round(ZOOM_S * FPS)
        for step in range(1, settle + 1):
            put(im := scene_frame(pair, titles, k, len(pairs), step, zones, cache), 1, f"{k}_b_mid" if step == first // 2 else "")
        put(im, round(HOLD_S * FPS), f"{k}_c_end")
        x, y = pair
        print(f"scene {k}: row {x['row']} {x['kind']}: left {x['code']} {x['seconds']:.2f} s {x['name']} {x['gap'] * 1000:.2f} mm, "
              f"right {y['code']} {y['seconds']:.2f} s", flush=True)
    put(table_frame(t, titles, rows, score(pairs)), round(TABLE_S * FPS), "9_table")
    enc.stdin.close()
    if enc.wait() != 0:
        raise SystemExit("ffmpeg failed")
    print(f"{a.out}: {total} frames, {total / FPS:.1f} s; all poses: left {t['left'].tolist()}, right {t['right'].tolist()} of {t['n']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
