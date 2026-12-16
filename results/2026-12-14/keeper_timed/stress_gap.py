# ---- 추가 확인(판정에 쓰지 않음): 2단계 틈의 실제 깜빡임에 두 후보 길을 넣은 재생 ----
# 가정: 로봇이 틈 동쪽 통로(1.70, Y)에 서서 서쪽 통로(1.11, Y)로 간다. 요청 시각은 bag의 plan 시각.
# planner 대역: 그때 격자에서 A(틈 직선)가 깨끗하면 A, 아니면 B(동쪽 통로 → 북쪽 y 0.55 → 서쪽 통로)가
# 깨끗하면 B, 둘 다 막히면 planner 실패. 통로 x는 그 bag 격자에서 세로 줄이 거의 늘 깨끗한 곳.
# 사용: python3 stress_gap.py /tmp/kb [Y]
import math
import pickle
import sys
from pathlib import Path

from replay_timed import CHANGES, _grid, judge, replay

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "pode" / "pode_plan_keep"))
from pode_plan_keep.route import KEEP, Timing, check_route  # noqa: E402

STEP = 0.01


def line(*corners):
    pts = [corners[0]]
    for a, b in zip(corners, corners[1:], strict=False):
        n = max(1, round(math.dist(a, b) / STEP))
        pts += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(1, n + 1)]
    return pts


def main(folder, y):
    a = line((1.70, y), (1.11, y))
    b = line((1.70, y), (1.70, 0.55), (1.11, 0.55), (1.11, y))
    timing = Timing()
    print(f"A {len(a)} 점, B {len(b)} 점, y {y}, 켬 값 {timing}")
    print("| bag | 판 | 요청 | 실패 | planner A/B | 바꿈 | BLOCKED/SHORTER | 왔다 갔다 | 돌려준 길 A↔B 바뀜 "
          "| 안전 1 사건 · 반응 최장 s · 넘음 | 안전 2 막힌 길 최장 s · 넘음 | 요청 틈에서 끊은 최장 s · 넘음 | 막은 수 |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for pkl in sorted(Path(folder).glob("s2*.pkl")):
        d = pickle.load(open(pkl, "rb"))
        grids, gi, plans, fails = d["grid"], -1, [], 0
        for p in d["plan"]:
            t = p["t"]
            while gi + 1 < len(grids) and grids[gi + 1]["t"] <= t:
                gi += 1
            if gi < 0:
                continue
            g = _grid(grids[gi])
            if check_route(g, a) == "open":
                plans.append((t, a))
            elif check_route(g, b) == "open":
                plans.append((t, b))
            else:
                plans.append((t, None))  # planner 실패: 노드처럼 지켜 둔 길과 시간 상태를 잊는다
                fails += 1
        picks = "/".join(str(sum(p is x for _, p in plans)) for x in (a, b))
        for name, t in (("끔", None), ("켬", timing)):
            rows = replay(d, t, plans)
            j = judge(rows, timing.hold_s)
            seq = [("A" if r["out"][len(r["out"]) // 2][1] < y + 0.1 else "B") for r in rows
                   if r["out"] is not None]
            flips = sum(x != y_ for x, y_ in zip(seq, seq[1:], strict=False))
            by = f"{j['by']['blocked']}/{j['by']['shorter']}"
            print(f"| {pkl.stem} | {name} | {len(rows)} | {fails} | {picks} | {j['changes']} | {by} | "
                  f"{j['flips']} | {flips} | {j['episodes']} · {j['react_max']:.2f} · {j['safety1']} | "
                  f"{j['blocked_max']:.2f} · {j['over']} | {j['cut_max']:.2f} · {j['cut_over']} | "
                  f"{j['notes'] or '-'} |")
            assert all(r["verdict"] in CHANGES + (KEEP, "fresh", "same", "failed") for r in rows)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/tmp/kb", float(sys.argv[2]) if len(sys.argv) > 2 else 0.22)
