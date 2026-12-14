# ---- 끔 대 켬 재생: 브랜치의 route.choose(노드와 같은 판정)에 bag 요청을 차례로 넣는다 ----
# 사용: python3 replay_timed.py /tmp/kb   (load_bag.py가 만든 pkl 폴더)
# 기준: docs/keeper_timed_1214/criteria.md (판 전에 커밋)
import math
import pickle
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "pode" / "pode_plan_keep"))
from pode_plan_keep import route  # noqa: E402
from pode_plan_keep.route import (  # noqa: E402
    FRESH,
    KEEP,
    OFF,
    OTHER,
    SAME,
    Grid,
    Timed,
    Timing,
    check_route,
    choose,
    distance_to,
    stale,
)

COSTMAP_TIMEOUT_S = 3.0
FLIP_S = 10.0
GAP_S = 5.0
CHANGES = (OFF, route.BLOCKED, route.SHORTER, route.SILENT)


def _grid(g):
    return Grid(origin_x=g["ox"], origin_y=g["oy"], yaw=g["yaw"], resolution=g["res"],
                width=g["w"], height=g["h"], data=g["data"])


def _same(a, b, rules=route.DEFAULT):
    """b가 a와 같은 길(로봇 둘레 off_route_m 밖의 점이 모두 same_route_m 안)."""
    if len(a) < 2 or len(b) < 2:
        return False
    far = [p for p in b if math.dist(p, b[0]) > rules.off_route_m]
    return bool(far) and max(distance_to(a, p) for p in far) < rules.same_route_m


# ---- 재생 하나 ----
def replay(d, timing=None, plans=None):
    """plans: [(t, 점들)]. 없으면 bag의 plan. 돌려준 길과 판정을 요청마다 남긴다."""
    timed = Timed(timing) if timing is not None else None
    grids = d["grid"]
    gi = -1
    kept, kept_goal = [], None
    rows = []
    for t, new in (plans if plans is not None else [(p["t"], p["pts"]) for p in d["plan"]]):
        while gi + 1 < len(grids) and grids[gi + 1]["t"] <= t:
            gi += 1
        grid = _grid(grids[gi]) if gi >= 0 else None
        old = grid is not None and stale(grids[gi]["t"], t, COSTMAP_TIMEOUT_S)
        goal = new[-1]
        got = choose(kept, kept_goal, new, goal, grid, old, t, timed=timed)
        rest = kept[got.start:]
        out = rest if got.verdict == KEEP else new
        if timed is not None:
            timed.answered(got.look, got.verdict, rest, t)
        returned = check_route(grid, out) if grid is not None and not old else route.UNKNOWN
        rows.append(dict(t=t, look=got.look, verdict=got.verdict, note=got.note, out=out,
                         left=rest, new=new, blocked=isinstance(returned, tuple)))
        kept, kept_goal = (out, kept_goal) if got.verdict == KEEP else (new, goal)
    return rows


# ---- 기준 항목 ----
def judge(rows, hold_s):
    changes = [r for r in rows if r["verdict"] in CHANGES]
    flips = 0
    for i, a in enumerate(changes):
        for b in changes[i + 1:]:
            if b["t"] - a["t"] > FLIP_S:
                break
            if _same(a["left"], b["new"]):
                flips += 1
                break
    # 돌려준 길이 막힌 채 이어진 구간(요청 시각 기준): 길이와, 끝이 바꿈이었으면 그 반응
    spans, start = [], None
    for r in rows:
        if r["blocked"] and start is None:
            start = r["t"]
        elif not r["blocked"] and start is not None:
            spans.append((r["t"] - start, r["verdict"] in CHANGES))
            start = None
    if start is not None:
        spans.append((rows[-1]["t"] - start, False))
    long_ = [s for s, _ in spans if s > hold_s + 1.0]
    reacts = [s for s, by_change in spans if by_change]
    # 같은 구간을 요청 틈(GAP_S 넘게 요청이 없음 = 주행 사이 · 회복 동작)에서 끊어 잰 값(기록용)
    cut, start, last = [], None, None
    for r in rows:
        if start is not None and r["t"] - last > GAP_S:
            cut.append(last - start)
            start = None
        if r["blocked"] and start is None:
            start = r["t"]
        elif not r["blocked"] and start is not None:
            cut.append(r["t"] - start)
            start = None
        last = r["t"]
    if start is not None:
        cut.append(last - start)
    notes = {}
    for r in rows:
        if r["note"]:
            notes[r["note"]] = notes.get(r["note"], 0) + 1
    return dict(requests=len(rows), changes=len(changes),
                by=dict((v, sum(r["verdict"] == v for r in changes)) for v in CHANGES),
                flips=flips, blocked_spans=len(spans), blocked_max=max((s for s, _ in spans),
                                                                       default=0.0),
                over=len(long_), react_max=max(reacts, default=0.0), notes=notes,
                cut_max=max(cut, default=0.0), cut_over=sum(c > hold_s + 1.0 for c in cut),
                looks=dict((k, sum(r["look"] == k for r in rows)) for k in (FRESH, SAME, OFF,
                                                                             OTHER)))


def matches(d, rows):
    """끔 재생이 bag의 plan_kept를 재현하는지(점 수 · 첫 점 · 끝 점 1 cm)."""
    ok = 0
    for r, k in zip(rows, d["kept"], strict=False):
        b = k["pts"]
        ok += (len(r["out"]) == len(b) and math.dist(r["out"][0], b[0]) < 0.01
               and math.dist(r["out"][-1], b[-1]) < 0.01)
    return ok


def main(folder):
    timing = Timing()
    print(f"켬 값: {timing}")
    print("| bag | 요청 | 재현(끔) | 판 | 판정 갈래 fresh/same/off/other | 바꿈 | OFF/BLOCKED/SHORTER/SILENT "
          "| 왔다 갔다 | 막힌 길 구간 수 · 최장 s | hold+1 넘음 | 요청 틈에서 끊은 최장 s · 넘음 | 시간 조건이 막은 수 |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for pkl in sorted(Path(folder).glob("*.pkl")):
        d = pickle.load(open(pkl, "rb"))
        for name, t in (("끔", None), ("켬", timing)):
            rows = replay(d, t)
            j = judge(rows, timing.hold_s)
            looks = "/".join(str(j["looks"][k]) for k in (FRESH, SAME, OFF, OTHER))
            by = "/".join(str(j["by"][v]) for v in CHANGES)
            same = f"{matches(d, rows)}/{len(d['kept'])}" if t is None else "-"
            print(f"| {pkl.stem} | {j['requests']} | {same} | {name} | {looks} | {j['changes']} | "
                  f"{by} | {j['flips']} | {j['blocked_spans']} · {j['blocked_max']:.2f} | "
                  f"{j['over']} | {j['cut_max']:.2f} · {j['cut_over']} | {j['notes'] or '-'} |")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/tmp/kb")
