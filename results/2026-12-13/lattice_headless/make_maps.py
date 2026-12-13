#!/usr/bin/env python3
"""카트 장면 지도 사본을 만든다: python3 make_maps.py OUT

1 cm 지도 arena_v7_a1에 카트 사각형과 겹치는 칸을 막힘(0)으로 칠한다. 카트 자리는 12-12 장면 파일
(results/2026-12-12/a3g_smac2d/scenes/e3q2_cart_{side,aisle}.yaml)의 movers에서 읽는다.
칠하는 규칙은 feat/lattice-hall-2026-12-09:results/2026-12-10/lattice_gz4/plan_check.py의 cart_cells다.
OUT/map_cart_side.{pgm,yaml}, OUT/map_cart_aisle.{pgm,yaml}
"""
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
SCENES = REPO / "results" / "2026-12-12" / "a3g_smac2d" / "scenes"
SRC = REPO / "tools" / "real_pode" / "maps" / "arena_v7_a1.yaml"
# 장면 이름: (장면 파일, 카트 mover 이름)
CARTS = {"cart_side": ("e3q2_cart_side.yaml", "side_cart"),
         "cart_aisle": ("e3q2_cart_aisle.yaml", "demo_cart")}


def cart_rect(scene: str) -> tuple[float, float, float, float]:
    path, mover = CARTS[scene]
    m = yaml.safe_load((SCENES / path).read_text(encoding="utf-8"))["movers"][mover]
    assert m["speed"] == 0.0 and len(m["path"]) == 1 and m["shape"] == "box"
    (cx, cy), (sx, sy) = m["path"][0], m["size"][:2]
    return cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2


def read_pgm(path: Path):
    raw = path.read_bytes()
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
        parts.append(raw[i:j].decode())
        i = j
    i += 1
    w, h = int(parts[1]), int(parts[2])
    assert parts[0] == "P5" and int(parts[3]) == 255
    return w, h, bytearray(raw[i:i + w * h])


def cart_cells(meta: dict, w: int, h: int, rect):
    """카트와 겹치는 칸(열, 이미지 행)."""
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    x0, y0, x1, y1 = rect
    c0, c1 = math.floor((x0 - ox) / res + 1e-9), math.ceil((x1 - ox) / res - 1e-9) - 1
    r0, r1 = math.floor((y0 - oy) / res + 1e-9), math.ceil((y1 - oy) / res - 1e-9) - 1
    return [(c, h - 1 - r) for c in range(c0, c1 + 1) for r in range(r0, r1 + 1)
            if 0 <= c < w and 0 <= r < h]


def make(out: Path) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    meta0 = yaml.safe_load(SRC.read_text(encoding="utf-8"))
    made = {}
    for scene in CARTS:
        meta = dict(meta0)
        w, h, px = read_pgm(SRC.parent / meta["image"])
        rect = cart_rect(scene)
        cells = cart_cells(meta, w, h, rect)
        for c, r in cells:
            px[r * w + c] = 0
        (out / f"map_{scene}.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode() + bytes(px))
        meta["image"] = f"map_{scene}.pgm"
        (out / f"map_{scene}.yaml").write_text(yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")
        made[scene] = out / f"map_{scene}.yaml"
        print(f"{scene}: rect {tuple(round(v, 4) for v in rect)}, map {w}x{h}, cells {len(cells)}")
    return made


if __name__ == "__main__":
    make(Path(sys.argv[1]))
