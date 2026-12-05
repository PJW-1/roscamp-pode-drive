"""적기만 하는 값(판정에 쓰지 않음): 선 자세로 고정한 곧은 띠(people_report.in_zone)에서 사람이 처음 나간 때와
마지막으로 나간 때(그 뒤 다시 들지 않음), 그 사이 다시 든 횟수, 마지막으로 나간 뒤 다시 움직일 때까지.
선 자리와 틈(1.139, 0.31) 사이 거리, 기다림 끝 까닭도 찍는다. 사용: python3 g7_lastexit.py <config> <leg json...>"""
import json, math, sys
from pathlib import Path
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w5-people/tools/nav_bench")
import people_report as pr  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
cfg = mv.load(sys.argv[1])
for f in sys.argv[2:]:
    rec = json.loads(Path(f).read_text(encoding="utf-8"))
    truth = mt.within(rec["truth"], rec["t_start"], rec["t_end"])
    names = rec.get("movers_names") or []
    people = [(i, cfg["movers"][n]) for i, n in enumerate(names) if n.startswith("p_")]
    vel = pr.speeds(truth)
    moved = [False] * len(vel)
    for k, (_, v) in enumerate(vel):
        moved[k] = (k > 0 and moved[k - 1]) or (v is not None and v > pr.GO_MPS)
    zone = [any(pr.in_zone(p[1:4], pr.mover_at(rec, i, p[0]), m.size[0]) for i, m in people) for p in truth]
    first = next((k for k, z in enumerate(zone) if z), None)
    stop = next((k for k in range(first, len(vel)) if moved[k] and vel[k][1] is not None and vel[k][1] < pr.STILL_MPS), None) if first is not None else None
    if stop is None:
        print(Path(f).name, "no stop"); continue
    fixed = truth[stop][1:4]
    inz = [any(pr.in_zone(fixed, pr.mover_at(rec, i, truth[k][0]), m.size[0]) for i, m in people) for k in range(len(truth))]
    first_exit = next((k for k in range(stop, len(truth)) if not inz[k]), None)
    last_in = max((k for k in range(stop, len(truth)) if inz[k]), default=None)
    last_exit = (last_in + 1) if last_in is not None and last_in + 1 < len(truth) else None
    reentries = sum(1 for k in range(max(stop, 1), len(truth)) if inz[k] and not inz[k - 1])
    go_after = lambda k0: next((k for k in range(k0, len(vel)) if vel[k][1] is not None and vel[k][1] > pr.GO_MPS), None) if k0 is not None else None
    g1, g2 = go_after(first_exit), go_after(last_exit)
    diag = [d for _, d in rec.get("people_diag", []) if isinstance(d, dict)]
    ends = [d.get("end_reason") for d in diag if d.get("event") == "wait_end"]
    gap = math.hypot(fixed[0] - 1.139, fixed[1] - 0.31)
    fmt = lambda a, b: None if a is None or b is None else round(truth[b][0] - truth[a][0] if b >= a else vel[b][0] - truth[a][0], 2)
    print(f"{Path(f).name:32s} {rec['status']:9s} stop_xy ({fixed[0]:.3f},{fixed[1]:.3f}) gap_d {gap:.3f} "
          f"reenter {reentries} first->last_exit {fmt(first_exit, last_exit)} "
          f"go-first_exit {None if g1 is None else round(vel[g1][0] - truth[first_exit][0], 2)} "
          f"go-last_exit {None if g2 is None or last_exit is None else round(vel[g2][0] - truth[last_exit][0], 2)} ends {ends}")
    ws = [t for t, d in rec.get("people_diag", []) if isinstance(d, dict) and d.get("event") == "wait_start"]
    we = [t for t, d in rec.get("people_diag", []) if isinstance(d, dict) and d.get("event") == "wait_end"]
    print(f"    times: stop {truth[stop][0]:.2f} first_exit {truth[first_exit][0] if first_exit is not None else None} "
          f"last_exit {truth[last_exit][0] if last_exit is not None else None} go {vel[g1][0] if g1 is not None else None} "
          f"wait_start {[round(t, 2) for t in ws]} wait_end {[round(t, 2) for t in we]}")
