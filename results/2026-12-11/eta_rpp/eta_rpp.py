#!/usr/bin/env python3
"""RPP ETA 프로필 세 값(nav_eta_speed_ratio, nav_turn_rps, nav_goal_tolerance_m)을 Gazebo 판 기록으로 잰다.

    python3 eta_rpp.py --run 1=<판 폴더> --run 2=<판 폴더> ... [--code <저장소 뿌리>] \
        [--json out.json] [--label "..."] > table.md

판 폴더에는 fleet_record.jsonl이 있어야 한다. ROS가 필요 없다(bag을 읽지 않는다).
기준은 같은 폴더의 criteria.md다. 이 파일의 상수(HOLD_*, END_* 등)는 criteria.md 3절의 값과 같아야 한다.

하는 일
1. 판마다 tools/replay.py로 기록을 재생해 "same as recorded"인지 본다. 다르면 그 판은 뺀다.
2. 다시 재생하며 0.5 s마다 core.traffic.leg_left()를 부른다(gz_eta.py와 같은 방법). 같은 순간에 프로필 값만
   바꾼 params로도 leg_left를 불러 조각 끝(SEGMENT_DONE)까지 남은 시간 예측(done_s)을 프로필마다 얻는다.
   leg_left는 상태를 바꾸지 않으므로 판단은 기록과 같다.
3. nav_goal 조각마다 기록의 받은 자세(on_robot_state)로 서서 기다린 구간, 끝 회전 시간과 각도, 달린 거리를 잰다.
4. 세 값을 내고(퍼짐 포함), 지금 값과 제안 값의 ETA 오차 표, 판 하나 빼고 맞추기(LORO), 한 줄 판정을 낸다.
"""
from __future__ import annotations

import argparse
import bisect
import dataclasses
import importlib.util
import json
import math
import random
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]

# ---- criteria.md 3절과 같은 값 ----
SAMPLE_EVERY_S = 0.5      # leg_left 표본 간격(gz_eta.py와 같음)
WINDOW_S = 1.0            # 속도 · 각속도 차분 폭(segments.py와 같음)
HOLD_V = 0.01             # 이보다 느리고
HOLD_W = 0.10             # 이보다 덜 돌면 서 있는 것
HOLD_MIN_S = 2.0          # 이만큼 넘게 서 있던 조각은 "기다림 있음"(깨끗하지 않음)
END_MOVE_V = 0.03         # 끝 회전의 시작 = 조각 끝 전 마지막으로 이 속도 이상이던 때
TURN_MIN_RAD = 0.30       # 끝 회전 각이 이보다 작으면 회전 속도 재기에서 뺀다
TURN_MIN_LEGS = 5         # 회전 속도를 정하려면 이만큼의 조각이 있어야 한다
RATIO_STEP, RPS_STEP = 0.01, 0.05
RATIO_MIN_CHANGE = 0.03   # |비율 - 지금 값| 이 이 값 넘게 달라야 바꿈 후보
RPS_MIN_CHANGE = 0.10     # |회전 - 지금 값| / 지금 값 이 이 값 넘게 달라야 바꿈 후보
MAE_GAIN = 0.05           # 제안 값이 깨끗한 조각 MAE를 이 몫 이상 줄여야 바꿈
BOOT_N, BOOT_SEED = 2000, 1211
SCAN_RATIO = (0.8, 0.84, 0.88, 0.92, 0.96, 1.0)  # --scan 참고 표
SCAN_RPS = (0.7, 0.8, 0.9, 1.0, 1.1, 1.2)

SEG_DONE = re.compile(r"^(\S+) seq (\d+) \((\w+)\) to (\S+)")
PROFILE_KEYS = ("nav_eta_speed_ratio", "nav_turn_rps", "nav_goal_tolerance_m")


def wrap(a):
    return math.remainder(a, math.tau)


def load_replay(root):
    sys.path.insert(0, str(Path(root) / "pc" / "fleet_core"))
    spec = importlib.util.spec_from_file_location("replay", Path(root) / "tools" / "replay.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["replay"] = mod
    spec.loader.exec_module(mod)
    return mod


# ---- 자세 자취: 속도 · 각속도, 서 있던 구간, 끝 회전 ----
class Poses:
    """한 로봇의 (t, x, y, yaw) 표본(받은 자세)."""

    def __init__(self, pts):
        pts = sorted(pts)
        self.t = [p[0] for p in pts]
        self.p = pts
        self.v, self.w = [], []
        j = k = 0
        n = len(pts)
        for i, q in enumerate(pts):
            while j < i and q[0] - pts[j][0] > WINDOW_S / 2:
                j += 1
            k = max(k, i)
            while k + 1 < n and pts[k + 1][0] - q[0] <= WINDOW_S / 2:
                k += 1
            dt = pts[k][0] - pts[j][0]
            if dt < 0.2:
                self.v.append(0.0)
                self.w.append(0.0)
                continue
            self.v.append(math.dist(pts[k][1:3], pts[j][1:3]) / dt)
            self.w.append(abs(wrap(pts[k][3] - pts[j][3])) / dt)

    def span(self, t0, t1):
        return range(bisect.bisect_left(self.t, t0), bisect.bisect_right(self.t, t1))

    def longest_hold(self, t0, t1):
        """t0 ~ t1 안에서 HOLD_V · HOLD_W 아래로 이어 서 있던 가장 긴 시간(첫 서 있음 다음 표본 사이).

        처음 앞으로 움직이기(속도 HOLD_V 이상) 전의 서 있음은 출발 지연 · 출발 회전이라 세지 않는다.
        """
        best, start, moved = 0.0, None, False
        for i in self.span(t0, t1):
            still = self.v[i] < HOLD_V and self.w[i] < HOLD_W
            if not still:
                moved = moved or self.v[i] >= HOLD_V
                start = None
                continue
            if not moved:
                continue
            if start is None:
                start = self.t[i]
            best = max(best, self.t[i] - start)
        return best

    def end_turn(self, t0, t1):
        """(끝 회전 시작 시각, 그 뒤 돈 각도 합). 끝 회전 시작 = t1 전 마지막으로 END_MOVE_V 이상이던 표본."""
        idx = list(self.span(t0, t1))
        if not idx:
            return t1, 0.0
        last = next((i for i in reversed(idx) if self.v[i] >= END_MOVE_V), None)
        start = idx[0] if last is None else last
        turned = sum(abs(wrap(self.p[i][3] - self.p[i - 1][3])) for i in range(start + 1, idx[-1] + 1))
        return self.t[start], turned

    def driven(self, t0, t1):
        idx = list(self.span(t0, t1))
        return sum(math.dist(self.p[i][1:3], self.p[i - 1][1:3]) for i in idx[1:])

    def at(self, t):
        i = min(max(bisect.bisect_left(self.t, t), 0), len(self.t) - 1)
        return self.p[i]


# ---- 재생 ----
def profile_params(base, prof):
    return dataclasses.replace(base, **{k: prof[k] for k in PROFILE_KEYS})


def replay_run(replay, record, run, profiles):
    """(same, 표본 목록, 조각 끝 {(order, seq): t}, 자세 {로봇: Poses}, 기록 params).

    표본: nav_goal 조각의 leg_left 값과 프로필마다의 done_s. same이 거짓이면 표본은 비운다.
    """
    res = replay.replay(record)
    _, entries, _ = replay._read(record)
    head, *rest = entries
    poses = {}
    ends = {}
    for e in rest:
        if e.get("in") == "on_robot_state":
            a = e["args"]
            poses.setdefault(a[0], []).append((e["t"], a[1], a[2], a[3]))
        elif e.get("out") == "EventOut" and e.get("code") == "SEGMENT_DONE":
            m = SEG_DONE.match(e["detail"])
            if m:
                ends.setdefault((m[1], int(m[2])), e["t"])
    poses = {r: Poses(v) for r, v in poses.items()}
    # "same as recorded"만 쓴다(비교 못 한 기록, 잘린 끝 줄, 기록 뒤 비교 못 한 줄은 뺀다)
    if not (res.same and res.compared and not res.cut_line and res.uncompared == 0):
        return False, [], ends, poses, head["params"], (
            f"same={res.same} line={res.line} compared={res.compared} cut={res.cut_line} uncompared={res.uncompared}")
    from fleet_core.fleet_map import FOLLOW_PATH, NAV_GOAL
    from fleet_core.traffic.zone.robots import ORDER
    from fleet_core.traffic.zone.routes import PASS
    now = [0.0]
    core = replay.start_core(head, lambda: now[0])
    traffic = core.traffic
    base = traffic.params
    swapped = {name: profile_params(base, prof) for name, prof in profiles.items()}

    def nav_legs():
        """{(로봇, 주문, seq): (cut 끝, 넘어감인가, 로봇 모형)}: 지금 nav_goal 조각을 달리는 운반 로봇."""
        out = {}
        for name, m in traffic._robots.items():
            route, mo, goal = m.route, m.move_order, m.goal
            if (name in traffic._cleaners or route is None or mo is None or goal is None
                    or goal.mode != ORDER or route.done >= len(route.edges)):
                continue
            cut = next((c for c in mo.cuts[:mo.given] if c[1] <= route.done < c[2]), None)
            if cut is None or route.edges[route.done].mode != NAV_GOAL:
                continue
            after = route.edges[cut[2]] if cut[2] < len(route.edges) else None
            out[(name, mo.id, cut[0])] = (cut[2], after is not None and after.mode in (NAV_GOAL, FOLLOW_PATH), m)
        return out

    samples, last = [], -math.inf
    for e in rest:
        if "in" not in e:
            continue
        now[0] = e["t"]
        getattr(core, e["in"])(*replay._arguments(e))
        if e["in"] != "tick" or now[0] - last < SAMPLE_EVERY_S:
            continue
        last = now[0]
        legs = {(g.robot, g.order_id, g.seq): g for g in traffic.leg_left() if g.mode == NAV_GOAL}
        cuts = nav_legs()
        keys = [k for k in legs if k in cuts]
        if not keys:
            continue
        eta, done = {}, {}
        try:
            for name, p in swapped.items():
                traffic.params = p
                # 판단에 쓰는 ETA: 조각 끝까지 _eta_left_s(..., PASS). 다음 edge가 nav_goal · 고정 경로면
                # nav_pass_m 앞에서 넘어가고, 아니면(후진 · route 끝) 서서 끝 방향으로 돈다
                eta[name] = {k: traffic._eta_left_s(cuts[k][2], cuts[k][2].route, cuts[k][0], PASS) for k in keys}
                # 기록용 leg_left done_s(12-02 도구와 같은 값, 참고)
                done[name] = {(g.robot, g.order_id, g.seq): g.done_s for g in traffic.leg_left()}
        finally:
            traffic.params = base
        for k in keys:
            g = legs[k]
            samples.append({"run": run, "robot": g.robot, "order_id": g.order_id, "seq": g.seq,
                            "t": now[0], "source": g.source, "left_m": g.left_m, "passes": cuts[k][1],
                            "pred": {name: eta[name][k] for name in swapped},
                            "done_s": {name: done[name].get(k) for name in swapped}})
    return True, samples, ends, poses, head["params"], ""


# ---- 조각 재기 ----
def measure_legs(samples, ends, poses, nav_speed, pass_m):
    """nav_goal 조각마다 한 행. 끝난 조각만.

    끝: 마지막 표본에서 다음 edge가 nav_goal · 고정 경로면 넘어감(PASS, 끝 회전 없음, 끝 nav_pass_m 앞에서 끝남),
    아니면 서서 돎(STOP). ETA 거리 = 첫 표본의 leg_left 거리(보고 경로 또는 곧은 선) − 넘어감이면 nav_pass_m.
    """
    first, lastsmp = {}, {}
    for s in samples:
        k = (s["run"], s["robot"], s["order_id"], s["seq"])
        if k not in first:
            first[k] = s
        lastsmp[k] = s
    legs = []
    for k, s0 in first.items():
        run, robot, oid, seq = k
        t1 = ends.get((oid, seq))
        if t1 is None or t1 <= s0["t"] or robot not in poses:
            continue
        ps = poses[robot]
        stop = not lastsmp[k]["passes"]
        hold = ps.longest_hold(s0["t"], t1)
        t_rot, turned = ps.end_turn(s0["t"], t1) if stop else (t1, 0.0)
        t_move = t_rot - s0["t"]
        rot_s = t1 - t_rot
        dist = max(0.0, s0["left_m"] - (0.0 if stop else pass_m))
        # (참고) 끝 회전을 시작한 자리에서 끝난 순간 자리까지 거리
        gap = math.dist(ps.at(t_rot)[1:3], ps.at(t1)[1:3]) if stop else None
        drv = ps.driven(s0["t"], t_rot)
        legs.append({"run": run, "robot": robot, "order_id": oid, "seq": seq, "t0": s0["t"], "t1": t1,
                     "dur_s": t1 - s0["t"], "stop": stop, "hold_s": hold, "clean": hold < HOLD_MIN_S,
                     "done_m": dist, "source": s0["source"], "t_move_s": t_move, "rot_s": rot_s,
                     "turn_rad": turned, "rot_start_gap_m": gap, "driven_m": drv,
                     "ratio_eta": dist / (nav_speed * t_move) if t_move > 0 else None,
                     "ratio_driven": drv / (nav_speed * t_move) if t_move > 0 else None})
    return legs


def pooled_ratio(legs, nav_speed, key="done_m"):
    num = sum(g[key] for g in legs)
    den = sum(nav_speed * g["t_move_s"] for g in legs)
    return num / den if den > 0 else None


def boot_ci(legs, fn):
    rng = random.Random(BOOT_SEED)
    vals = []
    for _ in range(BOOT_N):
        pick = [legs[rng.randrange(len(legs))] for _ in legs]
        v = fn(pick)
        if v is not None:
            vals.append(v)
    vals.sort()
    if not vals:
        return None, None
    return vals[int(0.025 * len(vals))], vals[min(len(vals) - 1, int(0.975 * len(vals)))]


def turn_legs(legs):
    return [g for g in legs if g["clean"] and g["stop"] and g["turn_rad"] >= TURN_MIN_RAD and g["rot_s"] > 0]


def pooled_rps(legs):
    t = sum(g["rot_s"] for g in legs)
    return sum(g["turn_rad"] for g in legs) / t if t > 0 else None


def quant(x, step):
    return round(round(x / step) * step, 4)


def propose(legs, cur, nav_speed, tol_yaml, runs=None):
    """(제안 프로필, 까닭 목록). 값마다 criteria.md 4절의 규칙. runs: 쓸 판 이름(없으면 legs에 있는 판)."""
    why = {}
    clean = [g for g in legs if g["clean"]]
    prop = dict(cur)
    r = pooled_ratio(clean, nav_speed)
    if r is None:
        why["nav_eta_speed_ratio"] = "no clean leg"
    else:
        runs = sorted(runs if runs is not None else {g["run"] for g in legs})
        per_run = [pooled_ratio([g for g in clean if g["run"] == x], nav_speed) for x in runs]
        c = cur["nav_eta_speed_ratio"]
        # 판마다 값이 모두 있고, 모두 지금 값의 같은 쪽(같은 값은 어느 쪽도 아님)
        side = {None if v is None or v == c else v > c for v in per_run}
        if abs(r - c) <= RATIO_MIN_CHANGE:
            why["nav_eta_speed_ratio"] = f"pooled {r:.3f} within {RATIO_MIN_CHANGE} of current"
        elif len(side) != 1 or None in side:
            why["nav_eta_speed_ratio"] = (f"pooled {r:.3f} but not every run is on the same side of current "
                                          "(or a run has no clean leg)")
        else:
            prop["nav_eta_speed_ratio"] = min(1.0, quant(r, RATIO_STEP))
            why["nav_eta_speed_ratio"] = (f"pooled {r:.3f} -> {prop['nav_eta_speed_ratio']}"
                                          + (" (capped at 1.0, the code accepts (0, 1])" if r > 1.0 else ""))
    tl = turn_legs(legs)
    rps = pooled_rps(tl)
    if len(tl) < TURN_MIN_LEGS or rps is None:
        why["nav_turn_rps"] = f"{len(tl)} turn legs (< {TURN_MIN_LEGS}): not measured, keep"
    elif abs(rps - cur["nav_turn_rps"]) / cur["nav_turn_rps"] <= RPS_MIN_CHANGE:
        why["nav_turn_rps"] = f"pooled {rps:.3f} rad/s within {RPS_MIN_CHANGE:.0%} of current"
    else:
        prop["nav_turn_rps"] = quant(rps, RPS_STEP)
        why["nav_turn_rps"] = f"pooled {rps:.3f} rad/s -> {prop['nav_turn_rps']}"
    if tol_yaml is not None and abs(tol_yaml - cur["nav_goal_tolerance_m"]) > 1e-9:
        prop["nav_goal_tolerance_m"] = tol_yaml
        why["nav_goal_tolerance_m"] = f"yaml general_goal_checker xy_goal_tolerance {tol_yaml} differs"
    else:
        why["nav_goal_tolerance_m"] = f"yaml general_goal_checker xy_goal_tolerance {tol_yaml} (same)"
    return prop, why


def err_list(samples, ends, name, legs_ok=None, key="pred"):
    errs = []
    for s in samples:
        t1 = ends.get((s["order_id"], s["seq"]))
        if t1 is None or t1 < s["t"]:
            continue
        if legs_ok is not None and (s["run"], s["robot"], s["order_id"], s["seq"]) not in legs_ok:
            continue
        d = s[key].get(name)
        if d is None:
            continue
        errs.append(d - (t1 - s["t"]))
    return errs


def summarise(errs):
    if not errs:
        return None
    a = sorted(abs(e) for e in errs)
    return {"n": len(errs), "bias": sum(errs) / len(errs), "mae": sum(a) / len(a),
            "p90": a[min(len(a) - 1, math.ceil(0.9 * len(a)) - 1)]}


def decide(cur, prop, cur_clean, prop_clean, n_runs, fold_better, n_folds):
    """criteria.md 4절 · 6절의 한 줄 판정. 쓸 판이 3판 아래면 늘 판정 못 함."""
    def vals(p):
        return f"{p['nav_eta_speed_ratio']} / {p['nav_turn_rps']} / {p['nav_goal_tolerance_m']}"
    if n_runs < 3:
        return f"UNDETERMINED: only {n_runs} usable run(s), the criteria need 3 or more"
    if prop == cur:
        return f"KEEP {vals(cur)}: no value passed its change rule"
    if cur_clean is None or prop_clean is None:
        return "UNDETERMINED: no clean-leg ETA samples"
    if prop_clean["mae"] > (1 - MAE_GAIN) * cur_clean["mae"]:
        return (f"KEEP {vals(cur)}: proposal {vals(prop)} does not cut clean MAE by {MAE_GAIN:.0%} "
                f"({cur_clean['mae']:.3f} -> {prop_clean['mae']:.3f} s)")
    if fold_better * 2 <= n_folds:
        return f"KEEP {vals(cur)}: proposal improves only {fold_better}/{n_folds} held-out runs"
    return (f"CHANGE to {vals(prop)}: clean MAE {cur_clean['mae']:.3f} -> {prop_clean['mae']:.3f} s, "
            f"held-out better {fold_better}/{n_folds}")


def read_yaml_values(root):
    import yaml
    nav = yaml.safe_load((Path(root) / "pode/pode_nav_config/params/nav2_params.yaml").read_text("utf-8"))
    tol = nav["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"]
    av = yaml.safe_load((Path(root) / "pode/pode_avoidance/params/avoidance.yaml").read_text("utf-8"))
    rps = av.get("follow_path_goal", {}).get("rotate_to_heading_angular_vel")
    return tol, rps


def fmt(v, f="{:.3f}"):
    return "-" if v is None else f.format(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="append", required=True, metavar="NAME=DIR")
    ap.add_argument("--code", default=str(REPO))
    ap.add_argument("--json", type=Path)
    ap.add_argument("--label", default="")
    ap.add_argument("--scan", action="store_true",
                    help="참고 표: 값 하나씩 바꿔 가며 판단 ETA MAE(판정에 안 씀)")
    a = ap.parse_args()
    replay = load_replay(a.code)
    tol_yaml, rps_yaml = read_yaml_values(a.code)
    runs = [tuple(x.split("=", 1)) for x in a.run]

    # 1차: 지금 값(기록 params)만으로 재생, 재기
    data, excluded, cur, nav_speed, pass_m = {}, {}, None, None, None
    for name, d in runs:
        rec = Path(d) / "fleet_record.jsonl"
        if not rec.exists():
            excluded[name] = "no fleet_record.jsonl"
            continue
        head = json.loads(rec.open(encoding="utf-8").readline())["params"]
        c = {k: head.get(k) for k in PROFILE_KEYS}
        if cur is None:
            cur, nav_speed, pass_m = c, head["nav_speed_mps"], head["nav_pass_m"]
        elif c != cur or head["nav_speed_mps"] != nav_speed or head["nav_pass_m"] != pass_m:
            excluded[name] = f"recorded profile {c} differs from the first run {cur}"
            continue
        same, smp, ends, poses, _, why = replay_run(replay, rec, name, {"current": cur})
        if not same:
            excluded[name] = f"replay differs from the record ({why})"
            continue
        data[name] = (rec, ends, poses, smp)
    if not data:
        print("no usable run:", excluded)
        return 3
    legs = []
    for name, (_, ends, poses, smp) in data.items():
        legs += measure_legs(smp, ends, poses, nav_speed, pass_m)
    names = sorted(data)
    prop, why = propose(legs, cur, nav_speed, tol_yaml, names)

    # 판 하나 빼고 맞추기(LORO): 나머지 판으로 제안을 내고 뺀 판에서 잰다
    fold_prof = {}
    if len(names) >= 3:
        for held in names:
            fp, _ = propose([g for g in legs if g["run"] != held], cur, nav_speed, tol_yaml,
                            [n for n in names if n != held])
            fold_prof[held] = fp
    profiles = {"current": cur, "proposed": prop, **{f"fold_{k}": v for k, v in fold_prof.items()}}
    scan = []
    if a.scan:
        for r in SCAN_RATIO:
            scan.append(("nav_eta_speed_ratio", r, dict(cur, nav_eta_speed_ratio=r)))
        for w in SCAN_RPS:
            scan.append(("nav_turn_rps", w, dict(cur, nav_turn_rps=w)))
        profiles.update({f"scan_{k}_{v}": p for k, v, p in scan})

    # 2차: 모든 프로필로 재생
    samples, ends_all = [], {}
    for name, (rec, ends, poses, _) in data.items():
        _, smp, ends2, _, _, _ = replay_run(replay, rec, name, profiles)
        samples += smp
        ends_all[name] = ends2
    # 조각 끝 시각은 판마다 따로 본다(주문 번호가 판마다 같다)
    first_t = {}
    for s in samples:
        first_t.setdefault((s["run"], s["robot"], s["order_id"], s["seq"]), s["t"])

    def stats(name, runs_=None, clean=True, key="pred", first=False):
        ok = {(g["run"], g["robot"], g["order_id"], g["seq"]) for g in legs if (g["clean"] or not clean)
              and (runs_ is None or g["run"] in runs_)}
        errs = []
        for r in (runs_ or names):
            pick = [s for s in samples if s["run"] == r
                    and (not first or first_t[(r, s["robot"], s["order_id"], s["seq"])] == s["t"])]
            errs += err_list(pick, ends_all[r], name, ok, key)
        return summarise(errs)

    clean_legs = [g for g in legs if g["clean"]]
    tl = turn_legs(legs)
    r_pool = pooled_ratio(clean_legs, nav_speed)
    r_ci = boot_ci(clean_legs, lambda L: pooled_ratio(L, nav_speed)) if clean_legs else (None, None)
    rd_pool = pooled_ratio(clean_legs, nav_speed, "driven_m")
    rps_pool = pooled_rps(tl)
    rps_ci = boot_ci(tl, pooled_rps) if tl else (None, None)

    cur_clean, prop_clean = stats("current"), stats("proposed")
    cur_all, prop_all = stats("current", clean=False), stats("proposed", clean=False)
    folds = []
    for held, fp in fold_prof.items():
        c, p = stats("current", [held]), stats(f"fold_{held}", [held])
        folds.append((held, fp, c, p))
    fold_better = sum(1 for _, _, c, p in folds if c and p and p["mae"] < c["mae"])
    verdict = decide(cur, prop, cur_clean, prop_clean, len(names), fold_better, len(folds))

    L = []
    if a.label:
        L += [f"> {a.label}", ""]
    L += ["## 판", "", "| 판 | 재생 | nav_goal 조각 | 깨끗한 조각 | 끝 회전 조각(회전 재기) |", "|---|---|---|---|---|"]
    for name, _ in runs:
        if name in excluded:
            L.append(f"| {name} | 뺌: {excluded[name]} | - | - | - |")
            continue
        g = [x for x in legs if x["run"] == name]
        L.append(f"| {name} | same | {len(g)} | {sum(x['clean'] for x in g)} | "
                 f"{sum(1 for x in g if x['stop'])} ({sum(1 for x in tl if x['run'] == name)}) |")
    L += ["", "## 잰 값", "", "| 값 | 지금 | 잰 값(모든 판) | 95 % 구간(조각 bootstrap) | 판마다 | 조각 수 | 제안 | 까닭 |",
          "|---|---|---|---|---|---|---|---|"]
    per_r = ", ".join(f"{n}: {fmt(pooled_ratio([g for g in clean_legs if g['run'] == n], nav_speed))}" for n in names)
    per_rps = ", ".join(f"{n}: {fmt(pooled_rps([g for g in tl if g['run'] == n]))}" for n in names)
    L.append(f"| nav_eta_speed_ratio (ETA 거리 / 움직인 시간) | {cur['nav_eta_speed_ratio']} | {fmt(r_pool)} | "
             f"{fmt(r_ci[0])} ~ {fmt(r_ci[1])} | {per_r} | {len(clean_legs)} | {prop['nav_eta_speed_ratio']} | "
             f"{why['nav_eta_speed_ratio']} |")
    L.append(f"| (참고) 달린 거리 / 움직인 시간 / nav_speed | - | {fmt(rd_pool)} | - | - | {len(clean_legs)} | - | 판정에 안 씀 |")
    L.append(f"| nav_turn_rps (끝 회전 각 / 시간) | {cur['nav_turn_rps']} | {fmt(rps_pool)} | {fmt(rps_ci[0])} ~ {fmt(rps_ci[1])} | "
             f"{per_rps} | {len(tl)} | {prop['nav_turn_rps']} | {why['nav_turn_rps']} |")
    gaps = sorted(g["rot_start_gap_m"] for g in tl if g["rot_start_gap_m"] is not None)
    L.append(f"| nav_goal_tolerance_m | {cur['nav_goal_tolerance_m']} | yaml {tol_yaml} | - | - | - | "
             f"{prop['nav_goal_tolerance_m']} | {why['nav_goal_tolerance_m']} |")
    L += ["", f"- nav_speed_mps {nav_speed}, yaml FollowPathGoal rotate_to_heading_angular_vel {rps_yaml}, "
          f"general_goal_checker xy_goal_tolerance {tol_yaml}.",
          f"- (참고) 끝 회전 시작에서 끝난 순간 자리까지 거리 가운데 값: "
          f"{fmt(gaps[len(gaps) // 2] if gaps else None)} m ({len(gaps)} 조각). 판정에 안 씀.",
          f"- 기다림 있는 조각(서 있던 시간 ≥ {HOLD_MIN_S} s): {sum(not g['clean'] for g in legs)}개, 빼고 쟀다.", ""]
    L += ["## ETA 오차 (예측 − 실제 조각 끝(SEGMENT_DONE)까지 시간, s, 0.5 s마다 표본)", "",
          "- 판단 ETA: `_eta_left_s(로봇, route, 조각 끝, PASS)`(관제가 조각 넘기기 · 구역 요청에 쓰는 값). 판정은 이것의 깨끗한 조각 MAE다.",
          "- leg_left done_s: 12-02 도구(gz_eta.py)의 기록용 값. 다음 조각을 보내기 전에는 넘어갈 조각에도 끝 회전을 더한다(참고).", "",
          "| 프로필 | 값 | 예측 | 묶음 | 표본 | 평균 오차 | MAE | 90 % 절대 |", "|---|---|---|---|---|---|---|---|"]
    for pname in ("current", "proposed"):
        pv = profiles[pname]
        vals = f"{pv['nav_eta_speed_ratio']} / {pv['nav_turn_rps']} / {pv['nav_goal_tolerance_m']}"
        rows = (("판단 ETA", "깨끗한 조각(판정)", stats(pname)),
                ("판단 ETA", "깨끗한 조각, 조각 첫 표본(참고)", stats(pname, first=True)),
                ("판단 ETA", "nav_goal 전부(참고)", stats(pname, clean=False)),
                ("leg_left done_s", "nav_goal 전부(참고)", stats(pname, clean=False, key="done_s")))
        for pred, grp, st in rows:
            if st:
                L.append(f"| {pname} | {vals} | {pred} | {grp} | {st['n']} | {st['bias']:+.3f} | {st['mae']:.3f} "
                         f"| {st['p90']:.3f} |")
    if folds:
        L += ["", "판 하나 빼고 맞추기(나머지 판으로 낸 제안을 뺀 판의 깨끗한 조각에서 잼):", "",
              "| 뺀 판 | 나머지로 낸 값 | 지금 MAE | 그 값 MAE |", "|---|---|---|---|"]
        for held, fp, c, p in folds:
            L.append(f"| {held} | {fp['nav_eta_speed_ratio']} / {fp['nav_turn_rps']} / {fp['nav_goal_tolerance_m']} | "
                     f"{fmt(c and c['mae'])} | {fmt(p and p['mae'])} |")
    if scan:
        L += ["", "참고(판정에 안 씀): 값 하나만 바꾸고 나머지는 지금 값일 때 판단 ETA의 깨끗한 조각 MAE / 평균 오차(s):", "",
              "| 값 | 바꾼 값 | MAE | 평균 오차 |", "|---|---|---|---|"]
        for k, v, _ in scan:
            st = stats(f"scan_{k}_{v}")
            L.append(f"| {k} | {v} | {fmt(st and st['mae'])} | {fmt(st and st['bias'], '{:+.3f}')} |")
    # criteria.md 2절의 늘리기 조건(3판일 때만 본다)
    grow = []
    if len(names) == 3:
        if len(clean_legs) < 30:
            grow.append(f"clean nav_goal legs {len(clean_legs)} < 30")
        if len(tl) < TURN_MIN_LEGS:
            grow.append(f"turn legs {len(tl)} < {TURN_MIN_LEGS}")
        if verdict.startswith("CHANGE") and fold_better == 2:
            grow.append("CHANGE with held-out better exactly 2/3")
    L += ["", f"늘리기 조건(criteria.md 2절, 3판일 때): {'; '.join(grow) if grow else '해당 없음'}"]
    L += ["", f"**판정: {verdict}**", ""]
    print("\n".join(L))
    if a.json:
        a.json.write_text(json.dumps({"label": a.label, "excluded": excluded, "current": cur, "proposed": prop,
                                      "why": why, "verdict": verdict, "grow": grow, "legs": legs,
                                      "ratio": {"pooled": r_pool, "ci": r_ci, "driven": rd_pool},
                                      "turn": {"pooled": rps_pool, "ci": rps_ci, "legs": len(tl)},
                                      "eta_error": {"current_clean": cur_clean, "proposed_clean": prop_clean,
                                                    "current_all": cur_all, "proposed_all": prop_all},
                                      "folds": [{"held": h, "profile": fp, "current": c, "fold": p}
                                                for h, fp, c, p in folds]},
                                     ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
