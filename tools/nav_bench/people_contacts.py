"""사람 앞 정지(TT-73) 판의 접촉을 하나씩 풀어 본다(읽기만): 판 기록(legs/*.json)의 접촉마다 그 순간의
로봇 속도 · yaw 속도, 기다림 여부(people_wait, 있으면 people_diag의 state), 사람 속도를 적는다.
  python3 tools/nav_bench/people_contacts.py --config tools/nav_bench/people_stop.yaml --legs OUT/legs [--scenario p_loop]
접촉은 people_report.py와 같다(몸과 사람 대역 사이 거리가 collision_m 이하로 내려간 때가 한 번).
"""
import argparse
import glob
import json
import math
import sys
from bisect import bisect_right
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
import people_report as pr  # noqa: E402


def last_at(rows, t):
    """t 이전(같은 때 포함) 마지막 기록의 값. 없으면 None."""
    k = bisect_right([r[0] for r in rows], t)
    return rows[k - 1][1] if k else None


def mover_speed(rec, i, t, window=pr.SPEED_WINDOW_S):
    """mover i의 t 무렵 속도: t 이전 마지막 기록과 그보다 window 넘게 앞선 마지막 기록 사이 거리 / 그 두 기록의 시간 차."""
    track = rec["movers"]
    times = [m[0] for m in track]
    k = max(bisect_right(times, t) - 1, 0)
    j = max(bisect_right(times, times[k] - window) - 1, 0)
    if times[k] <= times[j]:
        return None
    return math.dist(track[j][1 + i][:2], track[k][1 + i][:2]) / (times[k] - times[j])


def contacts(rec, cfg, body):
    """접촉마다 dict. 사람이 없거나 기록이 비면 빈 목록."""
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = mt.within(rec["truth"], t0, t1)
    names = rec.get("movers_names", [])
    people = [(i, cfg["movers"][n]) for i, n in enumerate(names) if n.startswith("p_")]
    if not people or not truth or not rec["movers"]:
        return []
    vel, rate = pr.speeds(truth), pr.turn_rates(truth)
    waits = rec.get("people_wait", [])
    diag = rec.get("people_diag", [])
    out, cur = [], None
    for k, (t, x, y, yaw) in enumerate(truth):
        shape = mv.to_world(body, x, y, yaw)
        d, who = min((mv.poly_dist(shape, mv.mover_shape(m, pr.mover_at(rec, i, t))), i)
                     for i, m in people)
        if d <= cfg["collision_m"]:
            if cur is None:
                line = last_at(diag, t)
                cur = {"t": t - t0, "robot_mps": vel[k][1], "robot_rps": rate[k][1],
                       "people_wait": last_at(waits, t),
                       "diag_state": line.get("state") if isinstance(line, dict) else None,
                       "person_mps": mover_speed(rec, who, t), "min_m": d, "until": t - t0}
                out.append(cur)
            cur["min_m"], cur["until"] = min(cur["min_m"], d), t - t0
        else:
            cur = None
    return out


def fmt(v, nd=3):
    return "-" if v is None else f"{v:.{nd}f}" if isinstance(v, float) else str(v)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--legs", required=True, nargs="+", help="folders with leg json files")
    ap.add_argument("--scenario", default="", help="only this scenario (e.g. p_loop)")
    args = ap.parse_args(argv)
    cfg = mv.load(args.config)
    body = mt.footprint()
    print("leg\tt_s\tuntil_s\trobot_mps\trobot_rps\tpeople_wait\tdiag_state\tperson_mps\tmin_m")
    for folder in args.legs:
        for path in sorted(glob.glob(str(Path(folder) / "*.json"))):
            rec = json.loads(Path(path).read_text(encoding="utf-8"))
            if args.scenario and rec.get("scenario") != args.scenario:
                continue
            for c in contacts(rec, cfg, body):
                print("\t".join([Path(path).name, fmt(c["t"], 2), fmt(c["until"], 2),
                                 fmt(c["robot_mps"]), fmt(c["robot_rps"]), fmt(c["people_wait"]),
                                 fmt(c["diag_state"]), fmt(c["person_mps"]), fmt(c["min_m"])]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
