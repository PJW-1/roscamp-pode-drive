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
    """b가 a와 같은 길: b의 모든 점이 a에서 same_route_m 안(기준 문구 그대로)."""
    if len(a) < 2 or not b:
        return False
    return max(distance_to(a, p) for p in b) < rules.same_route_m


# ---- 재생 하나 ----
def replay(d, timing=None, plans=None):
    """plans: [(t, 점들 또는 None)]. None은 planner 실패(노드처럼 지켜 둔 길과 시간 상태를 잊음).
    없으면 bag의 plan. 돌려준 길과 판정을 요청마다 남긴다."""
    timed = Timed(timing) if timing is not None else None
    grids = d["grid"]
    gi = -1
    kept, kept_goal = [], None
    rows = []
    for t, new in (plans if plans is not None else [(p["t"], p["pts"]) for p in d["plan"]]):
        while gi + 1 < len(grids) and grids[gi + 1]["t"] <= t:
            gi += 1
        if new is None:
            kept, kept_goal = [], None
            if timed is not None:
                timed.fresh()
            rows.append(dict(t=t, look="failed", verdict="failed", note=None, out=None, left=[],
                             new=None, found=route.UNKNOWN, blocked=None))
            continue
        grid = _grid(grids[gi]) if gi >= 0 else None
        old = grid is not None and stale(grids[gi]["t"], t, COSTMAP_TIMEOUT_S)
        goal = new[-1]
        got = choose(kept, kept_goal, new, goal, grid, old, t, timed=timed)
        rest = kept[got.start:]
        out = rest if got.verdict == KEEP else new
        if timed is not None:
            timed.answered(got.look, got.verdict, rest, t)
        # 돌려준 길의 막힘: 묵은 격자 · 격자 없음은 관찰 없음(None)
        returned = check_route(grid, out) if grid is not None and not old else route.UNKNOWN
        blocked = None if returned == route.UNKNOWN else isinstance(returned, tuple)
        rows.append(dict(t=t, look=got.look, verdict=got.verdict, note=got.note, out=out,
                         left=rest, new=new, found=got.found, blocked=blocked))
        kept, kept_goal = (out, kept_goal) if got.verdict == KEEP else (new, goal)
    return rows


# ---- 기준 항목 ----
def _spans(rows, gap_s=None):
    """돌려준 길이 막힌 채 이어진 구간 [(길이 s, 끝까지 열린 채인지)]. 관찰 없음(None)은 건너뛴다.
    gap_s를 주면 그보다 긴 요청 틈에서 끊는다(기록용)."""
    spans, start, last = [], None, None
    for r in rows:
        if r["blocked"] is None:
            continue
        if start is not None and gap_s is not None and r["t"] - last > gap_s:
            spans.append((last - start, False))
            start = None
        if r["blocked"] and start is None:
            start = r["t"]
        elif not r["blocked"] and start is not None:
            spans.append((r["t"] - start, False))
            start = None
        last = r["t"]
    if start is not None:
        spans.append((last - start, True))
    return spans


def judge(rows, hold_s):
    limit = hold_s + 1.0
    changes = [r for r in rows if r["verdict"] in CHANGES]
    flips = 0
    for i, a in enumerate(changes):
        for b in changes[i + 1:]:
            if b["t"] - a["t"] > FLIP_S:
                break
            if _same(a["left"], b["new"]):
                flips += 1
                break
    # 안전 1: 지켜 둔 길의 막힘을 처음 본 때부터 바꾼 때까지(바꾸지 않고 풀렸으면 그때까지)
    reacts, stuck, start = [], [], None
    for r in rows:
        if r["verdict"] in CHANGES or r["verdict"] == "failed":
            if start is not None:
                reacts.append(r["t"] - start)
            start = None
        elif r["look"] == OTHER and isinstance(r["found"], tuple):
            start = r["t"] if start is None else start
        elif r["look"] in (SAME, FRESH) or (r["look"] == OTHER and r["found"] == route.OPEN):
            if start is not None:
                stuck.append(r["t"] - start)
            start = None
    open_ = [] if start is None else [rows[-1]["t"] - start]
    # 안전 2: 돌려준 길이 막힌 채 남은 구간
    spans = _spans(rows)
    cut = _spans(rows, GAP_S)
    notes = {}
    for r in rows:
        if r["note"]:
            notes[r["note"]] = notes.get(r["note"], 0) + 1
    return dict(requests=len(rows), changes=len(changes),
                by=dict((v, sum(r["verdict"] == v for r in changes)) for v in CHANGES),
                flips=flips, episodes=len(reacts) + len(stuck) + len(open_),
                react_max=max(reacts, default=0.0),
                safety1=sum(x > limit for x in reacts + stuck + open_),
                blocked_spans=len(spans), blocked_max=max((x for x, _ in spans), default=0.0),
                over=sum(x > limit for x, _ in spans), open_spans=sum(o for _, o in spans),
                cut_max=max((x for x, _ in cut), default=0.0),
                cut_over=sum(x > limit for x, _ in cut), notes=notes,
                fails=sum(r["verdict"] == "failed" for r in rows),
                looks=dict((k, sum(r["look"] == k for r in rows)) for k in (FRESH, SAME, OFF,
                                                                             OTHER)))


def matches(d, rows):
    """끔 재생이 bag의 plan_kept를 재현하는지(점 수가 같고 모든 점이 차례로 1 cm 안)."""
    ok = 0
    for r, k in zip(rows, d["kept"], strict=False):
        b = k["pts"]
        ok += (r["out"] is not None and len(r["out"]) == len(b)
               and all(math.dist(p, q) < 0.01 for p, q in zip(r["out"], b, strict=True)))
    return ok


def main(folder):
    timing = Timing()
    print(f"켬 값: {timing}")
    print("| bag | 요청 | 재현(끔) | 판 | 판정 갈래 fresh/same/off/other | 바꿈 | OFF/BLOCKED/SHORTER/SILENT "
          "| 왔다 갔다 | 안전 1 막힘 사건 · 반응 최장 s · hold+1 넘음 | 안전 2 막힌 길 구간 · 최장 s · 넘음 "
          "| 요청 틈에서 끊은 최장 s · 넘음 | 시간 조건이 막은 수 |")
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
                  f"{by} | {j['flips']} | {j['episodes']} · {j['react_max']:.2f} · {j['safety1']} | "
                  f"{j['blocked_spans']} · {j['blocked_max']:.2f} · {j['over']} | "
                  f"{j['cut_max']:.2f} · {j['cut_over']} | {j['notes'] or '-'} |")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/tmp/kb")
