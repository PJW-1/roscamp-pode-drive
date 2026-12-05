"""막힘 복구(blocked_recovery) 판정용: nav_bench 판 기록(legs/*.json)에서 후진 구간을 센다.
  python3 tools/nav_bench/backup_report.py --config <장면 yaml> --legs ~/br_on/legs \\
      --logs ~/br_on/<장면>/launch_*.out --out ~/br_on/backups.csv
후진 구간은 cmd_vel vx가 BACK_VX보다 작은 명령이 GAP_S 안의 틈으로 이어진 묶음이다.
거리는 실제 위치(sim/truth)의 몸 방향 반대쪽 이동만 더한다(구간 끝 TAIL_S까지, 감속 포함).
몸과 장애물 거리는 report.py와 같은 몸 · 벽 · 진열대 · 움직이는 장애물로 잰다. closer_m은 장애물마다
따로 (후진 직전 거리 − 후진 동안 가장 가까운 거리)를 구해 그 가운데 큰 값이다.
refusals는 --logs의 behavior_server 후진 거절 WARN(REFUSED) 줄 가운데 그 판의 벽시계 구간
(판 기록 wall_t0 ~ wall_t1)에 찍힌 줄 수다. 로그나 구간이 없으면 비운다. 판마다 한 줄을 쓴다.
"""
import argparse
import csv
import json
import math
import sys
from bisect import bisect_left
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

BACK_VX = -0.01  # m/s. 이보다 작은 명령을 후진으로 본다
GAP_S = 0.5  # 이보다 짧은 틈은 한 구간으로 잇는다
TAIL_S = 0.5  # 구간 마지막 후진 명령 뒤 감속까지 본다
# Nav2 Jazzy DriveOnHeading::onCycleUpdate가 앞(후진이면 뒤)이 막혀 움직이기 전에 끝낼 때 내는 WARN
REFUSED = "Collision Ahead - Exiting DriveOnHeading"
COLUMNS = ("leg", "scenario", "status", "ok", "backups", "back_m", "max_back_m", "closer_m",
           "body_min_back_m", "contacts_back", "refusals", "max_disp_m", "collisions")


def segments(cmd, back_vx=BACK_VX, gap_s=GAP_S):
    """[(t0, t1)]: 후진 명령이 이어진 구간(첫 명령과 마지막 명령의 시각)."""
    out = []
    for t, vx, _ in cmd:
        if vx >= back_vx:
            continue
        if out and t - out[-1][1] <= gap_s:
            out[-1] = (out[-1][0], t)
        else:
            out.append((t, t))
    return out


def backward_m(truth, t0, t1):
    """[t0, t1] 안에서 몸 방향 반대쪽으로 실제 움직인 거리."""
    pts = [p for p in truth if t0 <= p[0] <= t1]
    return sum(max(0.0, -((q[1] - p[1]) * math.cos(p[3]) + (q[2] - p[2]) * math.sin(p[3])))
               for p, q in zip(pts, pts[1:], strict=False))


def clearances(truth, body, statics, movers, mover_track):
    """[(t, [장애물마다 몸 거리])]: 정지 장애물 다음에 움직이는 장애물 순서."""
    times = [m[0] for m in mover_track]
    out = []
    for t, x, y, yaw in truth:
        shape = mv.to_world(body, x, y, yaw)
        ds = [mv.poly_dist(shape, r) for r in statics]
        if movers and mover_track:
            k = min(bisect_left(times, t), len(times) - 1)
            ds += [mv.poly_dist(shape, mv.mover_shape(m, tuple(pose)))
                   for m, pose in zip(movers, mover_track[k][1:], strict=False)]
        out.append((t, ds))
    return out


def refusal_times(lines):
    """launch 로그 줄에서 후진 거절 WARN의 벽시계 시각(초) 목록."""
    out = []
    for line in lines:
        if REFUSED not in line:
            continue
        for part in line.split("[")[1:]:
            try:
                out.append(float(part.split("]", 1)[0]))
                break
            except ValueError:
                continue
    return out


def leg_row(rec, cfg, body, statics, name="", refusals=None):
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = mt.within(rec["truth"], t0, t1)
    cmd = mt.within(rec["cmd"], t0, t1)
    movers = [cfg["movers"][n] for n in rec.get("movers_names", [])]
    each = clearances(truth, body, statics, movers, rec.get("movers", []))
    clear = [(t, min(ds, default=math.inf)) for t, ds in each]
    segs = segments(cmd)
    lengths, closer, body_min, contacts = [], 0.0, math.inf, 0
    for a, b in segs:
        lengths.append(backward_m(truth, a, b + TAIL_S))
        during = [ds for t, ds in each if a <= t <= b + TAIL_S]
        before = [ds for t, ds in each if t <= a]
        if during:
            mins = [min(ds, default=math.inf) for ds in during]
            body_min = min(body_min, min(mins))
            contacts += mt.events_below([(0.0, d) for d in mins], cfg["collision_m"])
            if before:
                closer = max([closer] + [before[-1][i] - min(ds[i] for ds in during)
                                         for i in range(len(before[-1]))])
    start = truth[0][1:3] if truth else None
    goal = cfg["goal"]
    end_err = math.dist(truth[-1][1:3], (goal["x"], goal["y"])) if truth else None
    w0, w1 = rec.get("wall_t0"), rec.get("wall_t1")
    return {
        "leg": name, "scenario": rec["scenario"], "status": rec["status"],
        "ok": rec["status"] == "SUCCEEDED" and end_err is not None and end_err <= cfg["arrive_m"],
        "backups": len(segs), "back_m": sum(lengths), "max_back_m": max(lengths, default=0.0),
        "closer_m": closer, "body_min_back_m": None if body_min == math.inf else body_min,
        "contacts_back": contacts,
        "refusals": None if refusals is None or w0 is None or w1 is None
        else mt.count_between(refusals, w0, w1),
        "max_disp_m": max((math.dist(p[1:3], start) for p in truth), default=0.0),
        "collisions": mt.events_below(clear, cfg["collision_m"]),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", required=True)
    ap.add_argument("--legs", required=True, help="bench_node가 쓴 legs 폴더")
    ap.add_argument("--logs", nargs="*", help="후진 거절 줄을 셀 launch 로그(launch_*.out)")
    ap.add_argument("--out", help="CSV 파일. 비면 표준 출력")
    args = ap.parse_args(argv)
    cfg = mv.load(args.config)
    body, statics = mt.footprint(), mt.arena_rects()
    refusals = None
    if args.logs:
        refusals = refusal_times(line for f in args.logs
                                 for line in Path(f).expanduser().read_text(
                                     encoding="utf-8", errors="replace").splitlines())
    rows = [leg_row(json.loads(f.read_text(encoding="utf-8")), cfg, body, statics, f.name,
                    refusals)
            for f in sorted(Path(args.legs).expanduser().glob("*.json"))]
    out = open(args.out, "w", newline="", encoding="utf-8") if args.out else sys.stdout
    w = csv.DictWriter(out, fieldnames=COLUMNS)
    w.writeheader()
    w.writerows(rows)
    if args.out:
        out.close()
    return rows


if __name__ == "__main__":
    main()
