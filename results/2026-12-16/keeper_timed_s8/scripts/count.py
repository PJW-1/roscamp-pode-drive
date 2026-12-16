# ---- 길 바뀜 · 옆 통로 갈아탐 세기: 녹화와 재생에 같은 규칙을 쓴다 ----
import datetime
import math

SAME_M = 0.20       # 키퍼가 다른 길로 보는 거리(same_route_m)
SHELF_Y = 0.384     # 가운데 진열대 줄
# 목표로 달린 다섯 번(로봇 시계, 12-14): 이름, 첫 요청, 마지막 요청, 목표(관제 기록)
DRIVES = (("1", "20:16:52.6", "20:17:04.9", (1.66, 0.15)), ("2", "20:18:28.0", "20:19:02.0", (1.66, 0.15)),
          ("3", "20:20:26.6", "20:20:34.4", (0.38, 0.24)), ("4", "20:21:17.3", "20:21:35.0", (1.66, 0.15)),
          ("5", "20:23:03.3", "20:23:51.5", (1.66, 0.15)))
AISLES = (("서", -9.0, 0.704), ("틈", 1.014, 1.264), ("동", 1.574, 9.0))


def at(text):
    """"20:23:03.3"(12-14, 한국 시각) → epoch 초."""
    zone = datetime.timezone(datetime.timedelta(hours=9))
    return datetime.datetime.strptime("2026-12-14 " + text, "%Y-%m-%d %H:%M:%S.%f").replace(tzinfo=zone).timestamp()


def _seg(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = 0.0 if n == 0 else min(1.0, max(0.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


def far(line, way):
    """way의 점이 line에서 가장 멀리 벗어난 거리."""
    return max(min(_seg(p, a, b) for a, b in zip(line, line[1:])) for p in way)


def rest(line, robot):
    i = min(range(len(line)), key=lambda k: math.dist(line[k], robot))
    return line[min(i, len(line) - 2):]


def length(line):
    return sum(math.dist(a, b) for a, b in zip(line, line[1:]))


def aisle(line):
    """길이 진열대 줄을 처음 넘는 통로. 넘지 않으면 None."""
    for a, b in zip(line, line[1:]):
        if (a[1] <= SHELF_Y) != (b[1] <= SHELF_Y):
            x = a[0] + (b[0] - a[0]) * (SHELF_Y - a[1]) / (b[1] - a[1])
            return next((n for n, lo, hi in AISLES if lo < x < hi), "밖")
    return None


def back_and_forth(paths, window_s=10.0):
    """바꾼 뒤 window_s 안에 그 전 길(모든 점 SAME_M 안)로 다시 바꾼 수."""
    ways = [(t, w) for t, w in paths if len(w) >= 2]
    n, left = 0, []
    for (_, a), (t, b) in zip(ways, ways[1:]):
        if far(rest(a, b[0]), b) < SAME_M:
            continue
        n += any(t - s <= window_s and far(rest(old, b[0]), b) < SAME_M for s, old in left)
        left.append((t, a))
    return n


def changes(paths):
    """paths: 한 목표로 가는 동안의 [(시각, 점 목록)]. 이웃한 두 길을 견준다(사이의 계획 실패는 건너뛴다).
    돌려주는 것: [(시각, 벗어난 거리, 앞 통로, 새 통로, 옆 통로 갈아탐, 앞 길이, 새 길이)]"""
    out, prev = [], None
    for t, way in paths:
        if len(way) < 2:
            continue
        if prev is not None:
            left = rest(prev, way[0])
            d = far(left, way)
            if d >= SAME_M:
                a, b = aisle(left), aisle(way)
                out.append((t, d, a, b, a is not None and b is not None and a != b,
                            length(left), length(way)))
        prev = way
    return out
