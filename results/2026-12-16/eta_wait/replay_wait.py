#!/usr/bin/env python3
"""기록을 그 판의 관제 코드로 재생하며 ETA(끔)와 ETA + 예상 기다림(켬)의 오차를 잰다. 기준은 README.md다.

    python3 replay_wait.py --run 이름=<기록>@<관제 코드 뿌리> ... --json out.json > table.md

기다림 계산은 이 가지의 pc/fleet_core/fleet_core/traffic/zone/stand_wait.py를 그대로 쓴다.
"""
from __future__ import annotations

import argparse
import gzip
import importlib.util
import json
import math
import re
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
MODULE = REPO / "pc/fleet_core/fleet_core/traffic/zone/stand_wait.py"
SAMPLE_EVERY_S = 0.5
STOOD_S, STOOD_M, STOOD_RAD = 2.0, 0.02, 0.10
PERSON_WAIT_S = 3.0
SEG = re.compile(r"^(\S+) seq (\d+) \((\w+)\) to (\S+)")


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def worker(a) -> None:
    root = Path(a.code)
    sys.path.insert(0, str(root / "pc" / "fleet_core"))
    replay = load("replay", root / "tools" / "replay.py")
    record = Path(a.record)
    res = replay.replay(record)
    if not (res.same and res.compared and not res.cut_line and res.uncompared == 0):
        Path(a.out).write_text(json.dumps({"same": False}), encoding="utf-8")
        return
    import fleet_core.traffic.zone.robots  # noqa: F401
    from fleet_core.traffic.zone.routes import PASS
    W = load("fleet_core.traffic.zone.stand_wait", MODULE)
    _, entries, _ = replay._read(record)
    head, *rest = entries
    now = [0.0]
    core = replay.start_core(head, lambda: now[0])
    t = core.traffic
    clocks, samples, poses, ends, last = {}, [], {}, [], -math.inf
    for e in rest:
        if e.get("out") == "EventOut" and e.get("code") == "SEGMENT_DONE":
            m = SEG.match(e["detail"])
            if m:
                ends.append([m[1], int(m[2]), e["t"]])
        if "in" not in e:
            continue
        now[0] = e["t"]
        getattr(core, e["in"])(*replay._arguments(e))
        if e["in"] == "on_robot_state":
            name, x, y, yaw = e["args"][:4]
            poses.setdefault(name, []).append([e["t"], x, y, yaw])
            m = t._robots.get(name)
            if m is not None:
                clocks.setdefault(name, W.StandClock()).see(W.leg_key(m), x, y, yaw, now[0])
        if e["in"] != "tick" or now[0] - last < SAMPLE_EVERY_S:
            continue
        last = now[0]
        for name, m in t._robots.items():
            key = W.leg_key(m)
            if name in t._cleaners or key is None:
                continue
            mo, route = m.move_order, m.route
            cut = next((c for c in mo.cuts[:mo.given] if c[1] <= route.done < c[2]), None)
            if cut is None:
                continue
            off = t._eta_left_s(m, route, cut[2], PASS)
            wait = W.wait_s(clocks.get(name), m, now[0], PERSON_WAIT_S, t.params.blocked_mark_s)
            samples.append({"robot": name, "order": mo.id, "seq": cut[0], "mode": route.edges[route.done].mode,
                            "t": now[0], "off": off, "on": off + wait, "wait": wait,
                            "state": m.report.robot_state})
    Path(a.out).write_text(json.dumps({"same": True, "samples": samples, "ends": ends, "poses": poses}),
                           encoding="utf-8")


def longest_stand(poses, t0, t1) -> float:
    anchor, best = None, 0.0
    for t, x, y, yaw in poses:
        if not t0 <= t <= t1:
            continue
        if (anchor is None or math.dist(anchor[1:3], (x, y)) >= STOOD_M
                or abs(math.remainder(yaw - anchor[3], math.tau)) >= STOOD_RAD):
            anchor = (t, x, y, yaw)
        best = max(best, t - anchor[0])
    return best


def mae(v):
    return sum(abs(x) for x in v) / len(v) if v else None


def fmt(v):
    return "-" if v is None else f"{v:.3f}"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="append", default=[])
    ap.add_argument("--json", type=Path)
    for k in ("worker", "record", "code", "out"):
        ap.add_argument(f"--{k}", **({"action": "store_true"} if k == "worker" else {}))
    a = ap.parse_args()
    if a.worker:
        return worker(a)
    legs, runs = [], []
    with tempfile.TemporaryDirectory() as tmp:
        jobs = []
        for spec in a.run:
            name, rest = spec.split("=", 1)
            rec, code = rest.rsplit("@", 1)
            rec = Path(rec)
            if rec.suffix == ".gz":
                plain = Path(tmp) / f"{name}.jsonl"
                plain.write_bytes(gzip.decompress(rec.read_bytes()))
                rec = plain
            out = Path(tmp) / f"{name}.out.json"
            jobs.append((name, out, subprocess.Popen(
                [sys.executable, __file__, "--worker", "--record", str(rec), "--code", str(Path(code).expanduser()),
                 "--out", str(out)], stdout=subprocess.DEVNULL)))
        for name, out, p in jobs:
            if p.wait() != 0:
                raise SystemExit(f"{name}: worker failed")
            d = json.loads(out.read_text(encoding="utf-8"))
            n = 0
            if d["same"]:
                ends = {(o, s): t for o, s, t in d["ends"]}
                by = {}
                for s in d["samples"]:
                    by.setdefault((s["robot"], s["order"], s["seq"]), []).append(s)
                for (robot, order, seq), smp in by.items():
                    t1 = ends.get((order, seq))
                    smp = [s for s in smp if t1 is not None and s["t"] <= t1]
                    if not smp:
                        continue
                    n += 1
                    stood = longest_stand(d["poses"][robot], smp[0]["t"], t1)
                    legs.append({"run": name, "robot": robot, "order": order, "seq": seq, "mode": smp[0]["mode"],
                                 "stood_s": stood, "dur_s": t1 - smp[0]["t"],
                                 "off": [s["off"] - (t1 - s["t"]) for s in smp],
                                 "on": [s["on"] - (t1 - s["t"]) for s in smp],
                                 "wait": [s["wait"] for s in smp], "states": sorted({s["state"] for s in smp})})
            runs.append((name, d["same"], n))
    stood = [g for g in legs if g["stood_s"] >= STOOD_S]
    rest = [g for g in legs if g["stood_s"] < STOOD_S]
    off, on = ([e for g in stood for e in g[k]] for k in ("off", "on"))
    pair = [(x, y) for g in stood for x, y, w in zip(g["off"], g["on"], g["wait"], strict=True) if w > 0]
    diff = max((abs(x - y) for g in rest for x, y in zip(g["off"], g["on"], strict=True)), default=0.0)
    changed = sum(x != y for g in rest for x, y in zip(g["off"], g["on"], strict=True))
    print("| 판 | 재생 | 끝난 조각 | 서 있던 조각 |\n|---|---|---|---|")
    for name, same, n in runs:
        print(f"| {name} | {'same' if same else '**다름, 뺌**'} | {n} | {sum(g['run'] == name for g in stood)} |")
    print("\n| 서 있던 조각 | 종류 | 서 있은 시간 | 조각 시간 | 표본 | 더한 표본 | 끔 MAE | 켬 MAE | 상태 |\n"
          "|---|---|---|---|---|---|---|---|---|")
    for g in stood:
        print(f"| {g['run']} {g['order']} {g['seq']} | {g['mode']} | {g['stood_s']:.1f} | {g['dur_s']:.1f} | "
              f"{len(g['off'])} | {sum(w > 0 for w in g['wait'])} | {fmt(mae(g['off']))} | {fmt(mae(g['on']))} | "
              f"{' · '.join(g['states'])} |")
    print("\n| 묶음 | 표본 | 끔 MAE | 켬 MAE |\n|---|---|---|---|")
    print(f"| 서 있던 조각(판정) | {len(off)} | {fmt(mae(off))} | {fmt(mae(on))} |")
    print(f"| 그 가운데 기다림을 더한 표본(참고) | {len(pair)} | {fmt(mae([p[0] for p in pair]))} | "
          f"{fmt(mae([p[1] for p in pair]))} |")
    print(f"| 서지 않은 조각 | {sum(len(g['off']) for g in rest)} | {fmt(mae([e for g in rest for e in g['off']]))} | "
          f"{fmt(mae([e for g in rest for e in g['on']]))} |")
    print(f"\n- 서지 않은 조각 {len(rest)}개에서 켬과 끔이 다른 표본 {changed}개, 가장 큰 차이 {diff:.3f} s")
    if not stood:
        verdict = "재지 못함: 서 있던 조각 0개"
    else:
        verdict = "합격" if mae(on) < mae(off) and changed == 0 else "미달"
    print(f"\n**판정: {verdict}**")
    if a.json:
        a.json.write_text(json.dumps({"runs": runs, "legs": legs, "verdict": verdict}, ensure_ascii=False),
                          encoding="utf-8")


if __name__ == "__main__":
    main()
