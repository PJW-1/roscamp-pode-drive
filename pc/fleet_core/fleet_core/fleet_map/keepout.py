# ---- 출입 금지 영역 마스크와 PGM 그림 만들기 ----
from __future__ import annotations

import math
from itertools import pairwise

from .geometry import inside, segment_rect_distance
from .model import DOCK, NAV_GOAL, SHARED

# ---- 금지 사각형 계산과 격자 채우기 ----
BODY_HALF_WIDTH_M = 0.06
HAIR = 1e-6


def keepout_rects(site, pad: float = BODY_HALF_WIDTH_M) -> list[tuple]:
    zones = [(x0 - pad, y0 - pad, x1 + pad, y1 + pad)
             for zone in sorted(site.zones.values(), key=lambda z: z.id) if zone.kind != SHARED
             for x0, y0, x1, y1 in zone.rects]
    # keepout_extra는 덧대지 않고 그대로 더한다
    return zones + list(getattr(site, "keepout_extra", ()))


def filled(rects, width: int, height: int, resolution: float, origin) -> list[list[bool]]:
    grid = [[False] * width for _ in range(height)]

    def cells(lo: float, hi: float, start: float, count: int) -> range:
        return range(max(0, math.floor((lo - start) / resolution + HAIR)),
                     min(count, math.ceil((hi - start) / resolution - HAIR)))

    for x0, y0, x1, y1 in rects:
        for j in cells(y0, y1, origin[1], height):
            for i in cells(x0, x1, origin[0], width):
                grid[j][i] = True
    return grid


# ---- 도크를 Nav2 goal로 떠나는 곧은 선 둘레의 열린 상자 ----
def dock_openings(site, pad: float = BODY_HALF_WIDTH_M) -> list[tuple[str, tuple]]:
    opened = []
    for edge in site.edges():
        zone = site.zones[site.nodes[edge.a].zone]
        if edge.mode != NAV_GOAL or zone.kind == SHARED:
            continue
        start, end = edge.points[0], edge.points[-1]
        grown = [(x0 - pad, y0 - pad, x1 + pad, y1 + pad) for x0, y0, x1, y1 in zone.rects]
        rect = next((r for r in grown if inside(r, *start)), None)
        if rect is None:
            continue
        ex, ey = _leaving(rect, start, end)
        box = (min(start[0], ex) - pad, min(start[1], ey) - pad,
               max(start[0], ex) + pad, max(start[1], ey) + pad)
        clipped = (max(box[0], rect[0]), max(box[1], rect[1]),
                   min(box[2], rect[2]), min(box[3], rect[3]))
        if clipped[0] < clipped[2] and clipped[1] < clipped[3]:
            opened.append((zone.id, clipped))
    return opened


# ---- 지나가기 허락(keepout_dynamic): Nav2 goal 선의 몸 띠가 덧댄 dock 구역에 닿는가 ----
# 몸 띠 반폭은 몸 반폭 + pad(계획기가 곧은 선에서 비켜 가는 여유). 방향이 있는 급행(lane)은 보지 않는다
def crossed_zones(site, points, pad: float = BODY_HALF_WIDTH_M) -> list[str]:
    reach = BODY_HALF_WIDTH_M + pad
    found = []
    for zone in sorted(site.zones.values(), key=lambda z: z.id):
        if zone.kind != DOCK:
            continue
        grown = [(x0 - pad, y0 - pad, x1 + pad, y1 + pad) for x0, y0, x1, y1 in zone.rects]
        if any(segment_rect_distance(a, b, rect) < reach
               for a, b in pairwise(points) for rect in grown):
            found.append(zone.id)
    return found


def keepout_openings(site, pad: float = BODY_HALF_WIDTH_M) -> list[tuple]:
    return [rect for _, rect in dock_openings(site, pad)]


def _leaving(rect, start, end) -> tuple[float, float]:
    t = 1.0
    for lo, hi, a, b in ((rect[0], rect[2], start[0], end[0]),
                         (rect[1], rect[3], start[1], end[1])):
        if b > a:
            t = min(t, (hi - a) / (b - a))
        elif b < a:
            t = min(t, (lo - a) / (b - a))
    return start[0] + (end[0] - start[0]) * t, start[1] + (end[1] - start[1]) * t


# ---- 마스크 생성과 PGM 변환 ----
# held: 이 로봇이 쥔 구역(keepout_dynamic). 그 구역과 덧댄 띠는 열어 둔다. 비면 정적 마스크와 같다
def mask(site, width: int, height: int, resolution: float, origin,
         pad: float = BODY_HALF_WIDTH_M, held=()) -> list[list[bool]]:
    openings = dock_openings(site, pad)
    grid = filled(list(getattr(site, "keepout_extra", ())), width, height, resolution, origin)
    for zone in sorted(site.zones.values(), key=lambda z: z.id):
        if zone.kind == SHARED or zone.id in held:
            continue
        closed = filled([(x0 - pad, y0 - pad, x1 + pad, y1 + pad) for x0, y0, x1, y1 in zone.rects],
                        width, height, resolution, origin)
        opened = filled([rect for zid, rect in openings if zid == zone.id],
                        width, height, resolution, origin)
        for row, shut, gap in zip(grid, closed, opened, strict=True):
            for i, (is_shut, is_gap) in enumerate(zip(shut, gap, strict=True)):
                row[i] = row[i] or (is_shut and not is_gap)
    return grid


# OccupancyGrid data: 원점 줄부터, 막힌 칸 100 · 열린 칸 0 (map_server가 정적 PGM을 읽은 값과 같다)
def occupancy(grid) -> list[int]:
    return [100 if closed else 0 for row in grid for closed in row]


def pgm(grid) -> bytes:
    header = f"P5\n{len(grid[0])} {len(grid)}\n255\n".encode()
    return header + b"".join(bytes(0 if closed else 254 for closed in row)
                             for row in reversed(grid))


# ---- PGM 크기 읽기 ----
def pgm_size(data: bytes) -> tuple[int, int]:
    words = []
    for line in data[:512].split(b"\n"):
        words += line.split(b"#")[0].split()
        if len(words) >= 3:
            break
    if len(words) < 3 or words[0] != b"P5":
        raise ValueError("not a binary PGM (P5) picture")
    return int(words[1]), int(words[2])


# ---- 마스크 지도 설정 문자열 만들기 ----
def mask_yaml(image: str, resolution: float, origin) -> str:
    return (f"image: {image}\nmode: trinary\nresolution: {resolution}\n"
            f"origin: [{origin[0]}, {origin[1]}, 0.0]\nnegate: 0\n"
            "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
