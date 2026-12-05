"""사람 앞 정지(TT-73) 판의 지표: nav_bench 판 기록(legs/*.json)에서 사람과의 거리, 접촉, 정지 · 다시 출발 시간, 헛멈춤.
  python3 tools/nav_bench/people_report.py --config tools/nav_bench/people_stop.yaml --legs OUT/legs --out OUT/people.csv
판정 기준과 정의: docs/people_stop_criteria_2026-12-05.md. 사람 대역 자리와 로봇 자세는 Gazebo 참값이다.
"""
import argparse
import csv
import glob
import json
import math
import sys
from bisect import bisect_left
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

# 판정에 쓰는 기하(PeopleStop 기본값과 같다). 띠는 로봇 앞 곧은 띠로 어림한다(경로는 통로 안에서 거의 곧다)
FRONT = 0.04
HALF = 0.076
SLOW = 0.30
STILL_MPS = 0.01  # 이보다 느리면 섰다
GO_MPS = 0.02  # 이보다 빠르면 다시 간다
# 이보다 빠르게 돌면(같은 0.2 s 창의 yaw 변화 / 시간) 제자리 회전도 떠남으로 친다(G3, resume_last_s).
# pode_fsm이 "섰다"를 가르는 회전 문턱 stopped_turn_rps 0.1 rad/s(pode_fsm/params.py)와 같다
TURN_RPS = 0.1
SPEED_WINDOW_S = 0.2


def speeds(truth, window=SPEED_WINDOW_S):
    """(t, 속도 m/s): window 앞 자세와의 거리 / 시간. 판 첫머리처럼 창이 반도 안 차면 속도는 None."""
    out, j = [], 0
    for t, x, y, _ in truth:
        while truth[j][0] < t - window:
            j += 1
        dt = t - truth[j][0]
        out.append((t, math.dist((x, y), truth[j][1:3]) / dt if dt >= window / 2 else None))
    return out


def turn_rates(truth, window=SPEED_WINDOW_S):
    """(t, |yaw 속도| rad/s): speeds()와 같은 창. 창 안의 yaw 차이는 -pi~pi로 접는다."""
    out, j = [], 0
    for t, _, _, yaw in truth:
        while truth[j][0] < t - window:
            j += 1
        dt = t - truth[j][0]
        d = math.atan2(math.sin(yaw - truth[j][3]), math.cos(yaw - truth[j][3]))
        out.append((t, abs(d) / dt if dt >= window / 2 else None))
    return out


def mover_at(rec, k_name, t):
    """그 시각의 mover 자세(기록에서 t 직후)."""
    track = rec["movers"]
    times = [m[0] for m in track]
    k = min(bisect_left(times, t), len(times) - 1)
    return tuple(track[k][1 + k_name])


def in_zone(robot, pose, radius, half=HALF, front=FRONT, reach=SLOW):
    """사람(중심이 몸 앞면 앞)이 로봇 앞 곧은 띠(몸 앞면에서 reach, 중심선에서 half) 안에 몸이 걸쳤는가."""
    x, y, yaw = robot
    dx, dy = pose[0] - x, pose[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    fx, fy = c * dx + s * dy, -s * dx + c * dy
    return fx > front and abs(fy) <= half + radius and fx - radius - front <= reach


def leg_people(rec, cfg, body):
    """한 판의 사람 지표. 사람이 없는 판은 사람 칸이 None이다."""
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = mt.within(rec["truth"], t0, t1)
    names = rec.get("movers_names", [])
    people = [(i, cfg["movers"][n]) for i, n in enumerate(names) if n.startswith("p_")]
    waits = mt.within(rec.get("people_wait", []), t0, t1)
    rises = sum(1 for a, b in zip([(0, False)] + waits, waits, strict=False) if b[1] and not a[1])
    wait_s = sum(b[0] - a[0] for a, b in zip(waits, waits[1:], strict=False) if a[1])
    # 기록이 빈 판(자세가 없거나, 사람 장면인데 사람 자리가 없음)은 판정할 수 없다: no_data로 따로 센다
    no_data = not truth or (bool(people) and not rec["movers"])
    out = {"scenario": rec["scenario"], "repeat": rec["repeat"], "status": rec["status"],
           "start_ok": rec.get("start_ok"), "no_data": no_data, "waits": rises, "wait_s": wait_s, "person_min_m": None, "contacts": None,
           "entered": False, "stop_s": None, "resume_s": None, "closer_m": None,
           "resume_fixed_s": None, "resume_fixed_early_go": None,
           "resume_last_s": None, "resume_last_early_go": None, "turn_s": None}
    if not people or not truth or not rec["movers"]:
        return out
    dist = []
    for t, x, y, yaw in truth:
        shape = mv.to_world(body, x, y, yaw)
        dist.append((t, min(mv.poly_dist(shape, mv.mover_shape(m, mover_at(rec, i, t)))
                            for i, m in people)))
    out["person_min_m"] = min(d for _, d in dist)
    out["contacts"] = mt.events_below(dist, cfg["collision_m"])
    # 정지까지: 사람이 처음 띠(감속 구간)에 든 때부터, 그 뒤 한 번 움직였던 로봇이 처음 선 때까지
    vel = speeds(truth)
    moved = [False] * len(vel)
    for k, (_, v) in enumerate(vel):
        moved[k] = (k > 0 and moved[k - 1]) or (v is not None and v > GO_MPS)
    zone = [any(in_zone(p[1:4], mover_at(rec, i, p[0]), m.size[0]) for i, m in people)
            for p in truth]
    first = next((k for k, z in enumerate(zone) if z), None)
    if first is None:
        return out
    out["entered"] = True
    stop = next((k for k in range(first, len(vel))
                 if moved[k] and vel[k][1] is not None and vel[k][1] < STILL_MPS), None)
    if stop is None:
        return out
    out["stop_s"] = vel[stop][0] - truth[first][0]
    # 다시 출발까지: 선 뒤 사람이 띠에서 나간 때부터 다시 움직인 때까지
    clear = next((k for k in range(stop, len(zone)) if not zone[k]), None)
    # G5: 선 뒤 사람이 띠에 있는 동안 사람 쪽으로 더 다가간 길이(사람 거리가 준 만큼)
    held = [d for _, d in dist[stop:clear if clear is not None else len(dist)]]
    out["closer_m"] = max(0.0, held[0] - min(held)) if held else 0.0
    out["resume_fixed_s"], out["resume_fixed_early_go"] = resume_fixed(rec, truth, vel, stop, people)
    out["resume_last_s"], out["resume_last_early_go"], out["turn_s"] = resume_last(
        rec, truth, vel, stop, people)
    if clear is None:
        return out
    go = next((k for k in range(clear, len(vel)) if vel[k][1] is not None and vel[k][1] > GO_MPS),
              None)
    if go is not None:
        out["resume_s"] = vel[go][0] - truth[clear][0]
    return out


def resume_fixed(rec, truth, vel, stop, people):
    """G3 새 정의: (값, 일찍 감). 값은 로봇이 선 순간의 자세로 고정한 곧은 띠에서 사람이 처음 나간 때부터,
    그 뒤(같은 때 포함) 처음 움직인(속도 0.02 m/s 넘음) 때까지라 음수가 없다. 제자리 회전은 띠를 돌리지 않는다
    (12-05 p_stand 9: 회전을 "나감"으로 셌다). 사람이 나간 때 이미 움직이고 있으면 0이다. 사람이 끝까지 안
    나갔거나 나간 뒤 움직이지 않았으면 None(G3에서 못 찾음). 일찍 감: 선 뒤 사람이 고정 띠에 있는 동안
    움직였는가(적기만 한다). 사람이 선 순간 이미 고정 띠 밖이면 그 순간을 나간 때로 본다(12-05 resume_s와 같음)."""
    fixed = truth[stop][1:4]
    clear = next((k for k in range(stop, len(truth))
                  if not any(in_zone(fixed, mover_at(rec, i, truth[k][0]), m.size[0])
                             for i, m in people)), None)
    moving = [k for k in range(stop + 1, len(vel)) if vel[k][1] is not None and vel[k][1] > GO_MPS]
    early = any(k < clear for k in moving) if clear is not None else bool(moving)
    go = next((k for k in moving if clear is not None and k >= clear), None)
    if clear is None or go is None:
        return None, early
    return vel[go][0] - truth[clear][0], early


def resume_last(rec, truth, vel, stop, people):
    """G3 12-06 정의: (resume_last_s, resume_last_early_go, turn_s).
    고정 띠는 resume_fixed()와 같다(로봇이 선 순간(stop)의 자세로 고정한 곧은 띠, in_zone).
    - 움직임: stop 뒤 표본 k에서 속도(0.2 s 창)가 GO_MPS 0.02 m/s를 넘거나 yaw 속도(같은 창)가
      TURN_RPS 0.1 rad/s를 넘음. 제자리 회전도 움직임이다.
    - 떠남 D: stop 뒤 처음으로 "움직이면서 사람이 고정 띠 밖"인 표본.
    - 마지막 나감 E: D가 든 "사람이 고정 띠 밖" 구간의 첫 표본(D 앞에서 사람이 마지막으로 띠를 나간 때).
      사람이 stop부터 D까지 한 번도 띠에 없었으면 stop. 사람이 나갔다 다시 들면(p_pass가 같은 길로 돌아옴)
      다시 나간 때로 E가 옮겨 가므로 다시 든 동안 옳게 기다린 시간은 들어가지 않는다.
    - resume_last_s = t(D) - t(E). D가 E 구간 안이므로 음수가 없다. 사람이 나간 때 이미 움직이고 있으면 0.
      D가 없으면(마지막으로 나간 뒤 끝까지 움직이지 않음, 또는 사람이 끝까지 안 나감) None(G3에서 못 찾음).
    - resume_last_early_go: stop 뒤 D 전(D가 없으면 끝까지)에 사람이 고정 띠 안에 있는 동안 움직인 표본이
      있는가(제자리 회전 포함, 적기만 한다).
    - turn_s: D부터 처음으로 속도가 GO_MPS를 넘은 표본까지의 시간(D가 회전이면 회전 시간, 바로 앞으로 가면 0).
      D가 없거나 D 뒤 앞으로 가지 않으면 None."""
    fixed = truth[stop][1:4]
    rate = turn_rates(truth)
    zone = [any(in_zone(fixed, mover_at(rec, i, truth[k][0]), m.size[0]) for i, m in people)
            for k in range(len(truth))]

    def linear(k):
        return vel[k][1] is not None and vel[k][1] > GO_MPS

    def moving(k):
        return linear(k) or (rate[k][1] is not None and rate[k][1] > TURN_RPS)
    go = next((k for k in range(stop + 1, len(truth)) if moving(k) and not zone[k]), None)
    end = go if go is not None else len(truth)
    early = any(moving(k) and zone[k] for k in range(stop + 1, end))
    if go is None:
        return None, early, None
    exit_k = go
    while exit_k > stop and not zone[exit_k - 1]:
        exit_k -= 1
    ahead = next((k for k in range(go, len(truth)) if linear(k)), None)
    turn = vel[ahead][0] - vel[go][0] if ahead is not None else None
    return vel[go][0] - truth[exit_k][0], early, turn


def summarize(rows):
    """장면마다 판정에 쓰는 값. 못 찾은 판은 최대값에서 빼지 않고 따로 센다(그 기준의 실패):
    not_entered 사람 장면인데 사람이 띠에 들지 않은 판(장면이 안 일어남), stop_missing 띠에 들었는데
    서지 않은 판, resume_missing 선 뒤 사람이 떠났는데(또는 끝까지 안 떠나) 다시 가지 않은 판,
    no_data 기록이 비어 판정할 수 없는 판, start_bad 시작 자세가 틀린 판(start_ok 거짓).
    resume_fixed_*: G3 새 정의(resume_fixed()). resume_fixed_missing 선 판 가운데 값이 없는 판,
    resume_fixed_early 선 뒤 사람이 고정 띠에 있는 동안 움직인 판(적기만 한다).
    resume_last_*: G3 12-06 정의(resume_last()). resume_last_missing 선 판 가운데 값이 없는 판,
    resume_last_early 일찍 감(회전 포함) 판, turn_s_max 떠남부터 앞으로 갈 때까지의 가장 긴 시간."""
    out = {}
    for scenario in sorted({r["scenario"] for r in rows}):
        rs = [r for r in rows if r["scenario"] == scenario]

        def vals(key, rs=rs):
            return [r[key] for r in rs if r.get(key) is not None]
        people = [r for r in rs if r["person_min_m"] is not None]
        entered = [r for r in people if r["entered"]]
        stopped = [r for r in entered if r["stop_s"] is not None]
        mins, stops, goes, closer = (vals("person_min_m"), vals("stop_s"), vals("resume_s"),
                                     vals("closer_m"))
        fixed, last, turns = vals("resume_fixed_s"), vals("resume_last_s"), vals("turn_s")
        out[scenario] = {
            "legs": len(rs), "ok": sum(bool(r.get("ok")) for r in rs),
            "no_data": sum(bool(r.get("no_data")) for r in rs),
            "start_bad": sum(1 for r in rs if r.get("start_ok") is False),
            "contacts": sum(vals("contacts")), "person_min_m": min(mins) if mins else None,
            "not_entered": len(people) - len(entered),
            "stop_missing": len(entered) - len(stopped),
            "stop_s_max": max(stops) if stops else None,
            "resume_missing": sum(1 for r in stopped if r["resume_s"] is None),
            "resume_s_max": max(goes) if goes else None,
            "closer_m_max": max(closer) if closer else None,
            "resume_fixed_missing": sum(1 for r in stopped if r.get("resume_fixed_s") is None),
            "resume_fixed_s_max": max(fixed) if fixed else None,
            "resume_fixed_early": sum(1 for r in stopped if r.get("resume_fixed_early_go")),
            "resume_last_missing": sum(1 for r in stopped if r.get("resume_last_s") is None),
            "resume_last_s_max": max(last) if last else None,
            "resume_last_early": sum(1 for r in stopped if r.get("resume_last_early_go")),
            "turn_s_max": max(turns) if turns else None,
            "waits": sum(r["waits"] for r in rs), "blocked": sum(r.get("blocked", 0) for r in rs),
        }
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--legs", required=True, nargs="+", help="folders with leg json files")
    ap.add_argument("--out", required=True, help="csv file")
    args = ap.parse_args(argv)
    cfg = mv.load(args.config)
    body, statics = mt.footprint(), mt.arena_rects()
    rows = []
    for folder in args.legs:
        for path in sorted(glob.glob(str(Path(folder) / "*.json"))):
            rec = json.loads(Path(path).read_text(encoding="utf-8"))
            row = leg_people(rec, cfg, body)
            base = mt.leg_metrics(rec, cfg, body, statics)
            row.update(ok=base["ok"], time_s=base["time_s"], blocked=base["blocked"],
                       collisions=base["collisions"], body_min_m=base["body_min_m"])
            rows.append(row)
    if not rows:
        print("no legs", file=sys.stderr)
        return 1
    with open(args.out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for scenario, v in summarize(rows).items():
        print(f"{scenario}: " + ", ".join(f"{k} {x}" for k, x in v.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
