"""관제 기록(jsonl)에서 RPP 구간(follow_path, nav_goal)마다 출발 회전 · 순항 속도 · 끝 시간을 뽑는다.

기록의 세 가지 입력만 쓴다: 관제가 보낸 MoveOrderCmd(구간 목록), on_move_feedback(끝낸 구간 번호),
on_robot_state(10 Hz 자세). 로봇 쪽 bag은 쓰지 않는다. ROS가 필요 없다.

  python3 segments.py <기록.jsonl>=<날짜>,<판 이름> ... --out segments.csv
"""
import argparse
import csv
import json
import math
from collections import defaultdict

RPP_MODES = ("follow_path", "nav_goal")
MOVE_M = 0.03        # 출발 자리에서 이만큼 벗어나면 움직이기 시작한 것
STILL_MPS = 0.02     # 이 속도 밑이면 서 있는 것
CRUISE_TRIM_S = 1.0  # 순항 속도는 움직임 시작 뒤 · 끝 앞 이만큼을 뺀다
CRUISE_MIN_MPS = 0.04
CRUISE_MAX_W = 0.2   # 순항으로 치는 최대 각속도(rad/s)
WINDOW_S = 1.0


def wrap(a):
    return math.remainder(a, math.tau)


def path_length(points):
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))


def first_heading(points, min_m=0.05):
    start = points[0]
    for p in points[1:]:
        if math.dist(start[:2], p[:2]) >= min_m:
            return math.atan2(p[1] - start[1], p[0] - start[0])
    return None


def load(path):
    """(명령, 피드백, 자세)를 읽는다. 명령은 MoveOrderCmd와 MoveCmd(옛 단일 goal)를 같은 모양으로 맞춘다."""
    cmds, feeds, poses = [], [], defaultdict(list)
    goal_order = {}
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            d = json.loads(line)
            if d.get("out") == "MoveOrderCmd":
                goal_order[(d["robot"], d["goal_id"])] = d["order_id"]
                cmds.append(d)
            elif d.get("out") == "MoveCmd":
                order = f"goal{d['goal_id']}"
                goal_order[(d["robot"], d["goal_id"])] = order
                mode = "follow_path" if len(d.get("path", [])) >= 2 else "nav_goal"
                seg = {"seq_id": 1, "mode": mode, "path": d.get("path", []), "x": d["x"], "y": d["y"],
                       "yaw": d["yaw"]}
                cmds.append({"t": d["t"], "robot": d["robot"], "order_id": order, "base": [seg], "horizon": []})
            elif d.get("in") == "on_move_feedback":
                r, goal, done = d["args"][:3]
                feeds.append((d["t"], r, goal_order.get((r, goal)), done))
            elif d.get("in") == "on_move_result":
                r, goal, ok, _, *rest = d["args"]
                done = 1 if str(goal_order.get((r, goal), '')).startswith('goal') and ok else (rest[0] if rest else 0)
                if goal_order.get((r, goal)) is not None:
                    feeds.append((d["t"], r, goal_order[(r, goal)], done))
            elif d.get("in") == "on_robot_state":
                a = d["args"]
                poses[a[0]].append((d["t"], a[1], a[2], a[3], a[4]))
    return cmds, feeds, poses


def speeds(poses):
    """각 표본의 속도 · 각속도(앞뒤 WINDOW_S 폭 중심 차분)."""
    out = []
    n = len(poses)
    j = k = 0
    for i, p in enumerate(poses):
        while j < i and poses[i][0] - poses[j][0] > WINDOW_S / 2:
            j += 1
        k = max(k, i)
        while k + 1 < n and poses[k + 1][0] - p[0] <= WINDOW_S / 2:
            k += 1
        dt = poses[k][0] - poses[j][0]
        if dt < 0.2:
            out.append((0.0, 0.0))
            continue
        v = math.dist(poses[k][1:3], poses[j][1:3]) / dt
        w = abs(wrap(poses[k][3] - poses[j][3])) / dt
        out.append((v, w))
    return out


def speed_before(poses, i, span=0.6):
    """i번 표본 직전 span초 동안의 평균 속도(뒤만 본다)."""
    j = i
    while j > 0 and poses[i][0] - poses[j - 1][0] <= span:
        j -= 1
    dt = poses[i][0] - poses[j][0]
    return math.dist(poses[i][1:3], poses[j][1:3]) / dt if dt > 0.2 else 0.0


def segment_times(cmds, feeds):
    """구간(로봇, 주문, seq)마다 처음 base로 들어온 시각과 끝난 시각. seq는 주문 안에서 1부터 센다.

    첫 base 진입 뒤 경로가 바뀌었거나 base에서 빠졌다 다시 든 구간은 changed에 모은다(정확히 다시 세지 않는다).
    """
    base_at, info, changed = {}, {}, set()
    in_base, last_base = set(), {}
    for c in cmds:
        group = (c["robot"], c["order_id"])
        now = set()
        for pos, seg in enumerate(c["base"] + c.get("horizon", [])):
            key = (c["robot"], c["order_id"], seg["seq_id"])
            if pos < len(c["base"]):
                now.add(key)
                if key not in in_base:
                    base_at[key] = c["t"]
                elif info[key] != seg or key not in last_base.get(group, set()):
                    changed.add(key)
                info[key] = seg
                in_base.add(key)
            elif key not in in_base:
                info[key] = seg  # 아직 base에 안 든 구간은 가장 최근에 본 모양(다음 구간 모드 표시용)
        last_base[group] = now
    done_at = {}
    seen_done = defaultdict(int)
    for t, r, order, done in sorted(feeds, key=lambda f: f[0]):
        if order is None:
            continue
        for s in range(seen_done[(r, order)] + 1, done + 1):
            done_at.setdefault((r, order, s), t)
        seen_done[(r, order)] = max(seen_done[(r, order)], done)
    return base_at, done_at, info, changed


def analyse(path, date, run):
    cmds, feeds, poses = load(path)
    base_at, done_at, info, changed = segment_times(cmds, feeds)
    rows = []
    spd = {r: speeds(p) for r, p in poses.items()}
    for key, seg in sorted(info.items(), key=lambda kv: base_at.get(kv[0], 0.0)):
        r, order, s = key
        if seg["mode"] not in RPP_MODES or key not in done_at or key not in base_at:
            continue
        prev_done = done_at.get((r, order, s - 1))
        t0 = base_at[key]
        if prev_done is not None:
            t0 = max(t0, prev_done)
        t1 = done_at[key]
        ps = poses.get(r)
        if not ps or t1 <= t0:
            continue
        idx0 = next((i for i, p in enumerate(ps) if p[0] >= t0), None)
        if idx0 is None:
            continue
        x0, y0, yaw0 = ps[idx0][1:4]
        v_before = speed_before(ps, idx0)
        stationary = v_before < STILL_MPS
        end = (seg["x"], seg["y"])
        if seg["mode"] == "follow_path":
            length = path_length(seg["path"])
            target = first_heading(seg["path"])
        else:
            length = math.dist((x0, y0), end)
            target = math.atan2(end[1] - y0, end[0] - x0) if length > 0.05 else None
        # 움직임 시작
        i_move = next((i for i in range(idx0, len(ps)) if ps[i][0] <= t1
                       and math.dist(ps[i][1:3], (x0, y0)) >= MOVE_M), None)
        row = {"date": date, "run": run, "robot": r, "seq": s, "mode": seg["mode"], "t0": round(t0, 2),
               "dur_s": round(t1 - t0, 2), "len_m": round(length, 3), "stationary": int(stationary),
               "yaw0": round(yaw0, 3), "target": "" if target is None else round(target, 3),
               "turn_need": "" if target is None else round(abs(wrap(target - yaw0)), 3),
               "order": order, "path_changed": int(key in changed), "next_mode": (info.get((r, order, s + 1)) or {}).get("mode", ""),
               "end_yaw": round(seg["yaw"], 3)}
        if i_move is None:
            rows.append(row)
            continue
        t_move = ps[i_move][0]
        turned = sum(abs(wrap(ps[i][3] - ps[i - 1][3])) for i in range(idx0 + 1, i_move + 1))
        row.update(depart_s=round(t_move - t0, 2), turn_done=round(turned, 3))
        # 순항 속도: 움직임 시작 뒤 · 끝 앞을 뺀 곧은 구간의 중앙값
        vs = [spd[r][i][0] for i in range(i_move, len(ps)) if t_move + CRUISE_TRIM_S <= ps[i][0] <= t1 - CRUISE_TRIM_S
              and spd[r][i][0] >= CRUISE_MIN_MPS and spd[r][i][1] <= CRUISE_MAX_W]
        if len(vs) >= 5:
            vs.sort()
            row.update(cruise_mps=round(vs[len(vs) // 2], 4), cruise_n=len(vs))
        # 끝: 마지막으로 순항의 80 % 이상이던 때부터 끝까지
        if "cruise_mps" in row:
            last = None
            for i in range(i_move, len(ps)):
                if ps[i][0] > t1:
                    break
                if spd[r][i][0] >= 0.8 * row["cruise_mps"]:
                    last = ps[i][0]
            if last is not None:
                row["tail_s"] = round(t1 - last, 2)
        j1 = next((i for i, p in enumerate(ps) if p[0] >= t1), None)
        if j1 is not None and j1 + 5 < len(ps):
            row["ends_at_rest"] = int(spd[r][min(j1 + 5, len(ps) - 1)][0] < STILL_MPS)
        rows.append(row)
    return rows


FIELDS = ["date", "run", "robot", "order", "seq", "path_changed", "mode", "t0", "dur_s", "len_m", "stationary", "yaw0", "target",
          "turn_need", "depart_s", "turn_done", "cruise_mps", "cruise_n", "tail_s", "ends_at_rest",
          "next_mode", "end_yaw"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+", help="기록.jsonl=날짜,판")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rows = []
    for spec in args.inputs:
        path, _, meta = spec.partition("=")
        date, _, run = meta.partition(",")
        rows += analyse(path, date, run)
    with open(args.out, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} segments -> {args.out}")


if __name__ == "__main__":
    main()
