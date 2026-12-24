#!/usr/bin/env python3
"""고장마다의 셈(README.md 2.3 · 2.4). fault_judge.py <판 폴더>
판 중에 inject.py가 정한 막힘 · 풀림 시각(공식 값)을 그대로 쓰고, 판 뒤에 같은 정의로 다시 재어 함께 적는다(recheck).
고장 창(넣은 때 ~ 치운 때)마다: 접촉(참 자세 몸 다각형 ↔ 진열대 · 벽 · 판 상자 · 넣은 상자 · 사람 · 다른 로봇, 거리 0 이하),
관제 사건 수, 에이전트 호출 수(AGENT_USAGE 누계의 차). 판 전체: judge.py의 verdict.json에 넣은 물건과의 접촉을 더한다.
쓰는 파일: faults.json(고장 표 · 판 요약)."""
import csv
import gzip
import json
import math
import re
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import faultlib as fl  # noqa: E402

RULE_CODES = ("REROUTE", "ZONE_MARKED_BLOCKED", "GOAL_RETRY", "LOCAL_YIELD", "ROBOT_ISOLATED", "PLAN_FAIL", "BLOCKED")


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def tracks_of(folder):
    out = {}
    for r in read_csv(folder / "truth.csv"):
        out.setdefault(r["robot"], []).append((float(r["t"]), float(r["x"]), float(r["y"]), float(r["yaw"])))
    return out


def goals_of(folder):
    out = {}
    for r in read_csv(folder / "goals.csv"):
        out.setdefault(r["robot"], []).append((float(r["t"]), float(r["gx"]), float(r["gy"])))
    return out


def objects_of(folder):
    """넣은 물건: 이름 -> 자리 바뀜 목록 (t, poly 또는 None(치움))."""
    out = {}
    for r in read_csv(folder / "objects.csv"):
        t = float(r["t"])
        if r["on"] == "0":
            out.setdefault(r["name"], []).append((t, None))
        elif r["kind"] == "box":
            out.setdefault(r["name"], []).append((t, fl.rect_at(float(r["x"]), float(r["y"]), float(r["lx"]), float(r["ly"]), float(r["yaw"]))))
        else:
            out.setdefault(r["name"], []).append((t, fl.circle_poly(float(r["x"]), float(r["y"]))))
    return out


def at_time(changes, t):
    poly = None
    for ct, p in changes:
        if ct > t:
            break
        poly = p
    return poly


def contacts(tracks, objects, layout, t0, t1, step=0.02):
    """t0 ~ t1의 접촉: (무엇과 무엇, 처음 시각, 최소 거리 cm). 로봇 자세는 step마다 이어 본다."""
    found = {}
    dense = {r: _dense(tr, t0, t1, step) for r, tr in tracks.items()}
    names = sorted(dense)
    for r in names:
        for n, x, y, yaw in dense[r]:
            t = n * step
            body = fl.body_at(x, y, yaw)
            things = [("walls", s) for s in fl.STATICS] + list(layout.items())
            things += [(name, p) for name, ch in objects.items() if (p := at_time(ch, t)) is not None]
            for what, poly in things:
                if _far(x, y, poly):
                    continue
                d = fl.gap(body, poly)
                if d <= 0.0:
                    key = f"{r}:{what}"
                    found.setdefault(key, [t, 0.0])
    for i, a in enumerate(names):
        other = {n: (x, y, yaw) for n, x, y, yaw in dense[a]}
        for b in names[i + 1:]:
            for n, x, y, yaw in dense[b]:
                q = other.get(n)
                if q and math.hypot(q[0] - x, q[1] - y) <= 0.25 and fl.gap(fl.body_at(x, y, yaw), fl.body_at(*q)) <= 0.0:
                    found.setdefault(f"{a}:{b}", [n * step, 0.0])
    return {k: round(v[0], 2) for k, v in found.items()}


def _far(x, y, poly, reach=0.09):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return math.hypot(max(min(xs) - x, 0.0, x - max(xs)), max(min(ys) - y, 0.0, y - max(ys))) > reach + 0.01


def _dense(track, t0, t1, step):
    part = [p for p in track if t0 - 1.0 <= p[0] <= t1 + 1.0]
    out, k = [], 0
    if len(part) < 2:
        return out
    for n in range(math.ceil(max(t0, part[0][0]) / step), math.floor(min(t1, part[-1][0]) / step) + 1):
        t = n * step
        while k + 2 < len(part) and part[k + 1][0] < t:
            k += 1
        a, b = part[k], part[k + 1]
        u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        dt = b[0] - a[0]
        if math.hypot(b[1] - a[1], b[2] - a[2]) > 0.01 + 0.3 * dt or abs(math.remainder(b[3] - a[3], math.tau)) > 0.1 + 4.0 * dt:
            # 로봇이 낼 수 없는 빠르기(0.12 m/s, 1.4 rad/s): 고장을 넣느라 옮긴 사이다. 이으면 가운데 물체를 지난 것처럼 보인다
            u = float(u >= 1.0)
        out.append((n, a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * math.remainder(b[3] - a[3], math.tau)))
    return out


def touch_spans(tracks, objects, layout, robot, t0, t1, step=0.02, off=0.002):
    """robot이 t0 ~ t1에 닿아 있던 구간: {무엇: [(시작, 끝), ...]}. off 넘게 떨어져야 접촉이 끝난 것으로 본다(닿은 채 떨리는 것을 새 접촉으로 세지 않게)."""
    dense = {r: _dense(tr, t0, t1, step) for r, tr in tracks.items()}
    near = {r: {n: (x, y, yaw) for n, x, y, yaw in d} for r, d in dense.items() if r != robot}
    spans, on = {}, {}
    for n, x, y, yaw in dense[robot]:
        t, body, gaps = n * step, fl.body_at(x, y, yaw), {}
        things = [("walls", s) for s in fl.STATICS] + list(layout.items())
        things += [(name, p) for name, ch in objects.items() if (p := at_time(ch, t)) is not None]
        for what, poly in things:
            if not _far(x, y, poly):
                gaps[what] = min(gaps.get(what, math.inf), fl.gap(body, poly))
        for r, at in near.items():
            q = at.get(n)
            if q and math.hypot(q[0] - x, q[1] - y) <= 0.25:
                gaps[r] = fl.gap(body, fl.body_at(*q))
        for what in {*gaps, *on}:
            d = gaps.get(what, math.inf)
            if d <= 0.0:
                on.setdefault(what, t)
            elif d > off and what in on:
                spans.setdefault(what, []).append((on.pop(what), t))
    for what, s in on.items():
        spans.setdefault(what, []).append((s, t1))
    return spans


def usage_at(events, t):
    last = {}
    for e in events:
        if float(e["t"]) > t:
            break
        if e["code"] == "AGENT_USAGE":
            last = {k: float(v) for k, v in re.findall(r"(\w+)=([-0-9.]+)", e["detail"])}
    return last


def judge(folder):
    recs = [json.loads(line) for line in (folder / "faults.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    tracks, goals, objects = tracks_of(folder), goals_of(folder), objects_of(folder)
    layout = fl.layout_boxes(folder / "obstacles.yaml")
    events = read_csv(folder / "fleet_events.csv")
    faults, order = {}, []
    for r in recs:
        fid = r.get("fault")
        if not fid:
            continue
        f = faults.setdefault(fid, {"id": fid, "kind": fid.split("-", 1)[1]})
        if fid not in order:
            order.append(fid)
        w = r["what"]
        if w == "armed":
            f.update(armed=r["t"], name=r.get("name"))
        elif w == "injected":
            f.update(injected=r["t"], target=r.get("target"), frozen=r.get("frozen"), detail=r.get("detail"), objects=r.get("objects"))
        elif w == "stuck":
            f.update(stuck=r["at"], stuck_xy=r["xy"], target=r["target"], stuck_state=r.get("state"))
        elif w == "solved":
            f.update(solved=r["at"], took_s=r["took_s"])
        elif w == "cleared":
            f.update(cleared=r["t"], outcome=r["outcome"])
        elif w == "run_ended_during_fault":
            f.update(cleared=r["t"], outcome=f.get("outcome") or ("unfinished_" + r["phase"]))
    start = next((r for r in recs if r["what"] == "start"), None)
    for kind in (start or {}).get("schedule", []):  # 판이 끝나 걸지도 못한 고장
        fid = f"{start['kind']}-{kind}"
        if fid not in faults:
            faults[fid] = {"id": fid, "kind": kind}
            order.append(fid)
    end_t = max((float(e["t"]) for e in events), default=0.0)
    for f in faults.values():
        f.setdefault("outcome", "unfinished" if "injected" in f else "not_injected")  # 넣기 전에 판이 끝나면 못 넣음
        if "injected" not in f:
            continue
        t1 = f.get("cleared", end_t)
        hit = contacts(tracks, objects, layout, f["injected"], t1)
        f["contacts"] = hit
        inwin = [e for e in events if f["injected"] <= float(e["t"]) <= t1]
        f["events"] = dict(Counter(e["code"] for e in inwin))
        f["rule_events"] = {c: n for c, n in f["events"].items() if c in RULE_CODES}
        f["agent_events"] = {c: n for c, n in f["events"].items() if c.startswith("AGENT_")}
        u0, u1 = usage_at(events, f["injected"]), usage_at(events, t1)
        f["llm_calls"] = int(u1.get("calls", 0) - u0.get("calls", 0))
        f["llm_fake_calls"] = int(u1.get("fake_calls", 0) - u0.get("fake_calls", 0))
        # 다시 재기(판 뒤, 같은 정의)
        r = f.get("target")
        if r and r in tracks:
            near = fl.near_of(f["kind"], f.get("detail"))
            if f["kind"] == "F7" and f.get("frozen") in tracks:
                lead = next(((x, y) for t, x, y, _ in tracks[f["frozen"]] if t >= f["injected"]), None)
                near = (lead[0], lead[1], 0.9) if lead else None
            st = fl.first_stuck(tracks[r], f["injected"], f["injected"] + fl.no_effect_s(f["kind"]) + fl.STOP_S, near=near)
            f["recheck_stuck"] = round(st[0], 2) if st else None
            if st:
                sv = fl.solved_at(tracks[r], goals.get(r, []), st[0], st[1], st[0] + fl.LIMIT_S)
                f["recheck_took_s"] = round(sv - st[0], 2) if sv is not None else None
    return [faults[k] for k in order]


def truth_check(folder, rows, robots=("pode1", "pode2", "pode3"), most=0.2):
    """고장 창마다 세 로봇의 자리 기록(truth.csv)이 끊기지 않았는가. 빠진 동안의 접촉은 contacts()가 못 본다. 까닭 목록."""
    tracks = tracks_of(folder)
    end = max((tr[-1][0] for tr in tracks.values()), default=0.0)
    bad = []
    for f in rows:
        if "injected" not in f:
            continue
        t0, t1 = f["injected"], f.get("cleared", end)
        for r in robots:
            ts = [t0, *(p[0] for p in tracks.get(r, []) if t0 < p[0] < t1), t1]
            gap = max(b - a for a, b in zip(ts, ts[1:], strict=False))
            if gap > most:
                bad.append(f"truth of {r} missing for {gap:.1f} s in {f['id']}")
    return bad


def gzip_or_text(path):
    raw = path.read_bytes() if path.exists() else b""
    return (gzip.decompress(raw) if raw[:2] == b"\x1f\x8b" else raw).decode("utf-8", "replace")


TOUCH = ("hand", "choose")  # 로봇의 agent_touch를 켠 칸(run.sh)
NO_AGENT = ("rule", "back")  # 에이전트 복구를 끈 칸(back = 10 cm 후진 규칙, 12-23)


def arm_of(folder):
    m = re.search(r" arm (\w+) ", (folder / "meta.txt").read_text(encoding="utf-8"))
    return m[1] if m else "unknown"


def live_check(folder):
    """README 2.3: 실제로 뜬 진행 검사 · 계획기 값(run.sh가 live_params.txt에 묻어 둠). 다르면 까닭 목록."""
    f = folder / "live_params.txt"
    if not f.exists():
        return ["no live_params.txt"]
    want = {("carrier", "progress_checker.plugin"): "PoseProgressChecker", ("carrier", "progress_checker.movement_time_allowance"): "3.0",
            ("carrier", "GridBased.plugin"): "SmacPlanner2D", ("carrier", "GridBased.cost_travel_multiplier"): "4.0",
            ("cleaner", "progress_checker.plugin"): "SimpleProgressChecker", ("cleaner", "progress_checker.movement_time_allowance"): "10.0",
            ("cleaner", "GridBased.plugin"): "NavfnPlanner"}
    if arm_of(folder) not in NO_AGENT:  # 에이전트 칸: 에이전트의 곧은 이동은 충돌 검사를 켠 controller로(실물 AGENT_GUARD)
        want.update({("carrier", "guarded_controller_id"): "FollowPathGuarded",
                     ("carrier", "FollowPathGuarded.use_collision_detection"): "True"})
    if arm_of(folder) in TOUCH:  # 에이전트 움직임의 검사를 바꾼 칸(12-24). 보통 검사는 그 controller 안에서 끈다
        shim = "pode_touch_guard::TouchShim"
        want.update({("carrier", k): v for k, v in {
            "FollowPathGuarded.use_collision_detection": "False", "FollowPathGuarded.plugin": shim, "FollowPathGuarded.touch_look_s": "1.0",
            "FollowPathReverseGuarded.plugin": shim, "FollowPathReverseGuarded.touch_look_s": "2.0", "backup_guarded.plugin": "pode_touch_guard::TouchBackUp",
            "guarded_backup_action": "backup_guarded", "guarded_reverse_controller_id": "FollowPathReverseGuarded"}.items()})
    if arm_of(folder) in ("rl", "choose"):  # 에이전트의 RL 탈출을 켠 칸(results/2026-12-23/backup_then_ai)
        want.update({("carrier", "escape_controller_id"): "FollowPathRLEscape", ("carrier", "FollowPathRLEscape.policy"): "store_arena_escape_E1"})
    bad, log, seen = [], None, set()
    for line in f.read_text(encoding="utf-8").splitlines():
        parts = line.split(maxsplit=3)
        if len(parts) < 4:
            continue
        robot, node, key, got = parts
        need = want.get(("cleaner" if robot == "pode3" else "carrier", key))
        seen.add((robot, key))
        if need and "timed out" in got and key.endswith(".plugin"):
            # 2026-12-22 덧붙임(README 4.0): 묻기가 시간 초과면 launch.log의 plugin 만든 줄로 본다
            if log is None:
                log = gzip_or_text(folder / "launch.log")
            what = "progress_checker : progress_checker" if key.startswith("progress_checker") else "global planner plugin GridBased"
            made = re.search(rf"\[{robot}\.{node}\]: Created {what} of type (\S+)", log)
            got = f"(launch.log) {made[1]}" if made else got
        if need and need not in got:
            bad.append(f"live {robot} {key}: {got.strip()[:60]}")
    if arm_of(folder) not in NO_AGENT:  # 룰 칸은 앞 판과 같은 검사 그대로
        bad += [f"live {r} {key} not recorded" for r in ("pode1", "pode2") for who, key in want
                if who == "carrier" and (r, key) not in seen]
        bad += agent_check(folder)
    return bad


def agent_check(folder):
    """에이전트 칸의 판단이 정말 돌았는가. 못 뜬 에이전트는 모두 룰로 넘기므로 겉으로는 룰 칸과 같다(고르는 판 t1). 까닭 목록."""
    said = [e["detail"] for e in read_csv(folder / "fleet_events.csv") if e["code"] == "AGENT_DECISION"]
    # runner.py: 한 번 못 뜨면 끝까지 룰이다. 기록 파일과 판단 사건을 모두 본다
    broken = re.search(r"advisor could not start: (.*)", gzip_or_text(folder / "launch.log")) or re.search(r"((?:ModuleNotFound|Import)Error.*)", "\n".join(said))
    bad = [f"the agent did not start: {broken[1][:80]}"] if broken else []
    if arm_of(folder) in ("agent", "choose") and any(d.startswith("fake") for d in said):
        bad.append("fake answers in the agent arm")  # 키를 못 읽으면 가짜 모델이 답한다: 에이전트 성능으로 세지 않는다
    return bad


def main():
    folder = Path(sys.argv[1])
    rows = judge(folder)
    verdict = json.loads((folder / "verdict.json").read_text(encoding="utf-8")) if (folder / "verdict.json").exists() else {}
    started = any('"what": "start"' in line for line in (folder / "faults.jsonl").read_text(encoding="utf-8").splitlines())
    live = live_check(folder) + truth_check(folder, rows)
    obj_hits = sorted({k for f in rows for k in (f.get("contacts") or {}) if not k.split(":")[1].startswith(("walls", "pode", "middle", "south"))})
    run = {"valid": bool(verdict.get("valid")) and started and not live, "why": (verdict.get("why") or ([] if verdict else ["no verdict.json"])) + ([] if started else ["injector did not start"]) + live,
           "rtf": verdict.get("rtf"), "contacts_layout_robots": verdict.get("contacts"), "contacts_injected": obj_hits,
           "shipped": verdict.get("shipped"), "isolated": verdict.get("isolated"), "duration_s": verdict.get("duration_s")}
    (folder / "faults.json").write_text(json.dumps({"run": run, "faults": rows}, ensure_ascii=False, indent=1), encoding="utf-8")
    for f in rows:
        took = f.get("took_s")
        print(f"{f['id']:6} {f.get('name', ''):12} target={f.get('target')} outcome={f['outcome']} "
              f"injected={f.get('injected')} stuck={f.get('stuck')} took_s={took} recheck=({f.get('recheck_stuck')}, {f.get('recheck_took_s')}) "
              f"contacts={f.get('contacts')} rule={f.get('rule_events')} agent={f.get('agent_events')} llm={f.get('llm_calls')}")
    print("RUN " + json.dumps(run, ensure_ascii=False))


if __name__ == "__main__":
    main()
