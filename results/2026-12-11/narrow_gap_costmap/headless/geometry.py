"""헤드리스 비교의 길 모양 값(ROS 없이 시험한다): 장애물까지 최소 거리, 꺾임 수 · 꺾임 각 합."""
import math
from pathlib import Path

import numpy as np
import yaml

# 꺾임 정의(판 전 고정): 길을 Douglas–Peucker(허용 1 cm)로 줄인 꼭짓점에서 방향 변화를 본다
DP_TOL_M = 0.01
BEND_MIN_DEG = 5.0      # 이보다 작은 꼭짓점은 꺾임 묶음에 넣지 않는다
BEND_MERGE_M = 0.10     # 같은 쪽으로 이 거리 안에 이어진 꼭짓점은 꺾임 하나
BEND_COUNT_DEG = 15.0   # 묶음 합이 이 이상이면 꺾임 하나로 센다


def read_pgm(path: Path) -> np.ndarray:
    """P5 PGM(8비트)을 (세로, 가로) 배열로. 0행이 그림 맨 위."""
    data = Path(path).read_bytes()
    fields, pos = [], 0
    while len(fields) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            pos = data.index(b"\n", pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(data[pos:end])
        pos = end
    if fields[0] != b"P5" or int(fields[3]) > 255:
        raise ValueError(f"{path}: 8비트 P5 PGM만 읽는다")
    w, h = int(fields[1]), int(fields[2])
    pos += 1  # 머리 끝 공백 하나
    return np.frombuffer(data[pos:pos + w * h], dtype=np.uint8).reshape(h, w)


def occupied_cells(map_yaml: Path) -> tuple[np.ndarray, float]:
    """막힌 칸의 가운데 (N, 2) 세계 좌표와 칸 크기. trinary · negate 0 규칙(occ = (255 - 값) / 255)."""
    meta = yaml.safe_load(Path(map_yaml).read_text(encoding="utf-8"))
    img = read_pgm(Path(map_yaml).parent / meta["image"])
    occ = (255 - img.astype(float)) / 255.0
    if meta.get("negate", 0):
        occ = 1.0 - occ
    res = float(meta["resolution"])
    ox, oy = meta["origin"][:2]
    rows, cols = np.nonzero(occ > float(meta["occupied_thresh"]))
    h = img.shape[0]
    centers = np.stack([ox + (cols + 0.5) * res, oy + (h - 1 - rows + 0.5) * res], axis=1)
    return centers, res


def min_obstacle_distance(points, centers: np.ndarray, res: float) -> float:
    """길 점(로봇 중심)에서 가장 가까운 막힌 칸 가장자리까지 거리 m. 칸 안이면 0."""
    if not len(points) or not len(centers):
        return math.inf
    pts = np.asarray(points, dtype=float)
    best = math.inf
    half = res / 2.0
    for chunk in np.array_split(pts, max(1, len(pts) // 64)):
        dx = np.maximum(np.abs(chunk[:, None, 0] - centers[None, :, 0]) - half, 0.0)
        dy = np.maximum(np.abs(chunk[:, None, 1] - centers[None, :, 1]) - half, 0.0)
        best = min(best, float(np.sqrt(dx * dx + dy * dy).min()))
    return best


def interior(points, margin: float = 0.10) -> list:
    """길 양 끝에서 길 위 거리 margin m 안의 점을 뺀다(판 뒤에 더한 기록: 끝점이 최소 거리를 정하지 않게)."""
    pts = [tuple(p) for p in points]
    if len(pts) < 2:
        return []
    acc = [0.0]
    for a, b in zip(pts, pts[1:]):
        acc.append(acc[-1] + math.dist(a, b))
    total = acc[-1]
    return [p for p, s in zip(pts, acc, strict=True) if margin <= s <= total - margin]


def _seg_dist(p, a, b) -> float:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    if dx == 0 and dy == 0:
        return math.dist(p, a)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.dist(p, (ax + t * dx, ay + t * dy))


def simplify(points, tol: float = DP_TOL_M) -> list:
    """Ramer–Douglas–Peucker(되부름 없이)."""
    pts = [tuple(p) for p in points]
    if len(pts) < 3:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        best, k = -1.0, -1
        for m in range(i + 1, j):
            d = _seg_dist(pts[m], pts[i], pts[j])
            if d > best:
                best, k = d, m
        if k >= 0 and best > tol:
            keep[k] = True
            stack += [(i, k), (k, j)]
    return [p for p, kept in zip(pts, keep, strict=True) if kept]


def _turns(pts) -> list[tuple[float, float]]:
    """꼭짓점마다 (길 위 거리 m, 방향 변화 도, 왼쪽 +)."""
    out, s = [], 0.0
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        s += math.dist(a, b)
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        d = math.degrees(math.atan2(math.sin(h2 - h1), math.cos(h2 - h1)))
        out.append((s, d))
    return out


def bends(points) -> tuple[int, float]:
    """(꺾임 수, 꺾임 각 합 도). 각 합은 줄인 길의 모든 꼭짓점 |방향 변화| 합이다.
    수는 BEND_MIN_DEG 이상 꼭짓점 가운데 같은 쪽으로 BEND_MERGE_M 안에 이어진 것을 한 묶음으로 보고,
    묶음 합이 BEND_COUNT_DEG 이상인 묶음 수다."""
    turns = _turns(simplify(points))
    total = sum(abs(d) for _, d in turns)
    count, group, last = 0, 0.0, None
    for s, d in turns:
        if abs(d) < BEND_MIN_DEG:
            continue
        if last is not None and s - last[0] <= BEND_MERGE_M and (d > 0) == (last[1] > 0):
            group += abs(d)
        else:
            count += group >= BEND_COUNT_DEG
            group = abs(d)
        last = (s, d)
    count += group >= BEND_COUNT_DEG
    return int(count), total
