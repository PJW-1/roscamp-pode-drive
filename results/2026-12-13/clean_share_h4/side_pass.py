"""옆으로 지나가기(side-pass) 찾기: clean_share 판에서 운반 로봇이 서쪽 빈 바닥에서 움직이는 청소 로봇 옆을
CLEAN_YIELD 없이 지나간 때를 참 자세로 센다. ROS 없이 도는 순수 함수(참 자세 읽기는 cs_judge.py가 analyze_gz.truth로 한다).

사건 하나 = 다음을 모두 채우는 한 순간(운반 로봇마다 따로 센다)
- 운반 로봇 중심과 청소 로봇 중심의 거리가 NEAR_M 이하이고, 그 순간 앞뒤 LOCAL_WIN_S 안에서 가장 작다(거리의 극소)
- 그 순간 두 로봇 중심이 모두 서쪽 빈 바닥 WEST 상자 안이다
- 그 순간 청소 로봇 중심이 넓은 곳 청소 줄 넷(WEST_LINES) 가운데 하나에서 LINE_TOL_M 안이다
- 그 순간 운반 로봇 속력 >= CARRIER_MIN_MPS, 청소 로봇 속력 >= CLEANER_MIN_MPS
  (속력은 앞뒤 SPEED_HALF_S 사이 참 자세 이동 거리 / 시간)
- 그 운반 로봇 이름이 설명에 든 관제 CLEAN_YIELD 사건이 그 순간 ± YIELD_WIN_S 안에 없다
참 자세의 시각과 fleet_record.jsonl의 t는 같은 시뮬 시계다(12-12 s1212h4b 3_on에서 확인: 상태 보고와 참 자세가 같은 시각에 2 cm 안).
"""
from __future__ import annotations

import bisect
import math
import re

WEST = (0.0, 0.654, 0.20, 0.754)  # (x0, x1, y0, y1) 서쪽 빈 바닥
# 넓은 곳 청소 줄 넷((x0, y0), (x1, y1)): v7 줄 0 · 1 · 3 · 4. 줄 2(y 0.488)는 넓은 쪽 빈 거리가 모자라
# clean_share가 쓰지 않는다(설계 메모 2절). 청소 로봇이 줄을 따라 쓰는 중인 순간만 센다
WEST_LINES = (((0.138, 0.312), (0.588, 0.312)), ((0.138, 0.413), (0.588, 0.413)),
              ((0.138, 0.588), (0.638, 0.588)), ((0.138, 0.663), (0.588, 0.663)))
LINE_TOL_M = 0.03
NEAR_M = 0.40
LOCAL_WIN_S = 1.0  # 극소: 앞뒤 이만큼 안에서 거리가 가장 작다
CARRIER_MIN_MPS = 0.03
CLEANER_MIN_MPS = 0.02
SPEED_HALF_S = 0.25
YIELD_WIN_S = 2.0
MAX_GAP_S = 0.5  # 운반 로봇 참 자세 표본 사이가 이보다 벌어진 곳에서는 끼워 넣지 않는다
CLEANER = "pode3"
CARRIERS = ("pode1", "pode2")


def inside(x: float, y: float, box=WEST) -> bool:
    return box[0] <= x <= box[1] and box[2] <= y <= box[3]


def seg_dist(p, a, b) -> float:
    """점 p와 선분 a-b 사이 거리."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    f = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)
    f = min(1.0, max(0.0, f))
    return math.dist(p, (a[0] + f * dx, a[1] + f * dy))


def on_line(x: float, y: float) -> bool:
    return any(seg_dist((x, y), a, b) <= LINE_TOL_M for a, b in WEST_LINES)


def at(seq: list, times: list, t: float):
    """seq(시각순 (t, x, y, ...))를 시각 t에 선형으로 끼운 (x, y). 범위 밖이거나 표본 사이가 MAX_GAP_S보다 넓으면 None."""
    i = bisect.bisect_left(times, t)
    if i < len(times) and times[i] == t:
        return seq[i][1], seq[i][2]
    if i == 0 or i >= len(times):
        return None
    a, b = seq[i - 1], seq[i]
    if b[0] - a[0] > MAX_GAP_S:
        return None
    f = (t - a[0]) / (b[0] - a[0])
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])


def speed(seq: list, times: list, t: float):
    """t 앞뒤 SPEED_HALF_S 사이 이동 거리 / 시간(m/s). 끼울 수 없으면 None."""
    p, q = at(seq, times, t - SPEED_HALF_S), at(seq, times, t + SPEED_HALF_S)
    if p is None or q is None:
        return None
    return math.dist(p, q) / (2 * SPEED_HALF_S)


def yield_times(rec: list, carrier: str) -> list[float]:
    """fleet_record의 관제 CLEAN_YIELD 사건 가운데 설명에 그 운반 로봇 이름이 든 것의 시각."""
    name = re.compile(rf"\b{re.escape(carrier)}\b")
    return [r["t"] for r in rec if r.get("out") == "EventOut" and r.get("code") == "CLEAN_YIELD"
            and "t" in r and name.search(r.get("detail") or "")]


def local_minima(ts: list, ds: list) -> list[int]:
    """ds[i]가 앞뒤 LOCAL_WIN_S 안에서 가장 작은 i(같은 값이 이어지면 첫 것만).
    창 안에 거리를 모르는 표본(None: 참 자세가 MAX_GAP_S보다 비었다)이 있으면 극소로 보지 않는다(세지 않는 쪽)."""
    out, lo, n = [], 0, len(ts)
    for i in range(n):
        if ds[i] is None:
            continue
        while ts[lo] < ts[i] - LOCAL_WIN_S:
            lo += 1
        ok = True
        j = lo
        while j < n and ts[j] <= ts[i] + LOCAL_WIN_S:
            d = ds[j]
            if d is None or d < ds[i] or (d == ds[i] and j < i):
                ok = False
                break
            j += 1
        if ok:
            out.append(i)
    return out


def detect(truth: dict, rec: list, cleaner: str = CLEANER, carriers=CARRIERS) -> dict:
    """참 자세(로봇 -> [(t, x, y, yaw)])와 fleet_record 줄 -> {"events": [...], "candidates": [...]}.

    candidates는 거리 극소 <= NEAR_M인 모든 순간(조건마다 참 · 거짓), events는 그 가운데 모든 조건을 채운 것.
    unseen_s: 청소 로봇이 넓은 곳 상자 안 청소 줄 위에서 움직이는데(속도를 모르면 움직인다고 본다) 운반 로봇 참 자세를
    끼울 수 없던 시간(초, 운반 로봇별 합).
    0보다 크면 그 사이의 옆 지나감을 볼 수 없었다(사건 0이면 판정 못 함, cs_judge)."""
    cseq = sorted(truth.get(cleaner) or [])
    ctimes = [p[0] for p in cseq]
    cands, unseen = [], {}
    for k in carriers:
        kseq = sorted(truth.get(k) or [])
        ktimes = [p[0] for p in kseq]
        if not kseq or not cseq:
            continue
        ds, blind = [], 0.0
        for j, (t, x, y, *_) in enumerate(cseq):
            p = at(kseq, ktimes, t)
            ds.append(None if p is None else math.dist(p, (x, y)))
            if p is None and j + 1 < len(cseq) and inside(x, y) and on_line(x, y):
                vc = speed(cseq, ctimes, t)
                if vc is None or vc >= CLEANER_MIN_MPS:  # 서 있는 청소 로봇 옆으로는 옆 지나감이 없다
                    blind += min(cseq[j + 1][0] - t, MAX_GAP_S)
        unseen[k] = round(blind, 2)
        ys = yield_times(rec, k)
        for i in local_minima(ctimes, ds):
            if ds[i] > NEAR_M:
                continue
            t, cx, cy = cseq[i][0], cseq[i][1], cseq[i][2]
            kx, ky = at(kseq, ktimes, t)
            vk, vc = speed(kseq, ktimes, t), speed(cseq, ctimes, t)
            near_yield = [round(y, 2) for y in ys if abs(y - t) <= YIELD_WIN_S]
            c = {"t": round(t, 2), "carrier": k, "dist_m": round(ds[i], 3),
                 "carrier_xy": (round(kx, 3), round(ky, 3)), "cleaner_xy": (round(cx, 3), round(cy, 3)),
                 "carrier_mps": None if vk is None else round(vk, 3),
                 "cleaner_mps": None if vc is None else round(vc, 3),
                 "in_west": inside(kx, ky) and inside(cx, cy),
                 "cleaner_on_line": on_line(cx, cy),
                 "carrier_moving": vk is not None and vk >= CARRIER_MIN_MPS,
                 "cleaner_moving": vc is not None and vc >= CLEANER_MIN_MPS,
                 "clean_yield_near": near_yield}
            c["side_pass"] = c["in_west"] and c["cleaner_on_line"] and c["carrier_moving"] and c["cleaner_moving"] and not near_yield
            cands.append(c)
    cands.sort(key=lambda c: c["t"])
    return {"events": [c for c in cands if c["side_pass"]], "candidates": cands, "unseen_s": unseen,
            "thresholds": {"west": WEST, "west_lines": WEST_LINES, "line_tol_m": LINE_TOL_M, "near_m": NEAR_M, "local_win_s": LOCAL_WIN_S,
                           "carrier_min_mps": CARRIER_MIN_MPS, "cleaner_min_mps": CLEANER_MIN_MPS,
                           "speed_half_s": SPEED_HALF_S, "yield_win_s": YIELD_WIN_S}}
