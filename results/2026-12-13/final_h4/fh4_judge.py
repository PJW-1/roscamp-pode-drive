#!/usr/bin/env python3
"""마지막 H4 판정(창 2, 사용자 12-13 18:30 지시 C). 기준은 README 2절(판 전에 적음).

  fh4_judge.py run <판 폴더> --src <빌드 소스 트리> --want <R0 params_check.json> [--scene s2] [--json out]
      한 판 → JSON {"verdict": PASS | FAIL | UNDETERMINED | INVALID, "items": {...}, "why": [...], "record": {...}}
      끝 코드 0 PASS, 4 FAIL, 3 UNDETERMINED, 5 INVALID(다시 돌 판), 2 사용법
  fh4_judge.py final <판 뿌리>/h4 [--json out]
      장애물 없는 판(1 ~ 3_on)과 카트 판(4 ~ 5_on)의 장면 판정 → 끝 코드 0 둘 다 PASS, 4 FAIL 있음, 3 그 밖

숫자는 빌드 소스 트리의 원본 도구가 낸다(고치지 않고 그 자리에서 돈다):
  h4_judge.py(results/2026-12-11/narrow_gap_costmap/scripts/h4): --check(무효), 판 행 · 항목
  dock_check.py(results/2026-12-11/team_dev_sync/g4): D2 · D3
  h4_obj_judge.py(이 폴더, 창 1 ae4fdb0a1): 카트 판의 a · b · i · e
여기서 더 세는 것: 끝 상태(robots.csv · fleet_robots.csv), DOCK_FRONT 줄 수(events.csv), CLEAN_STUCK 기록.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
H4_JUDGE = Path("results/2026-12-11/narrow_gap_costmap/scripts/h4/h4_judge.py")
DOCK_CHECK = Path("results/2026-12-11/team_dev_sync/g4/dock_check.py")
ROBOTS = ("pode1", "pode2", "pode3")
CLEANER = "pode3"
O_IN_BLOCKED_S = 191.6   # 사용자 12-13 18:30: 청소 로봇이 O_IN 앞에 이보다 오래 서 있으면 막힘
FRESH_S = 5.0            # 끝 상태로 볼 robots.csv 줄은 판 끝에서 이 안
MOVED_M = 0.05           # CLEAN_STUCK 뒤 이만큼 움직이면 "움직임"
PLAIN = (1, 2, 3)
CART = (4, 5)
# 판정 항목(README 2절). 값 True 지킴 · False 못 지킴 · None 판정 못 함
ITEMS = ("orders_8_of_8", "contact_0", "all_robots_idle_end", "pode_fsm_deaths_0", "dock_D2", "dock_D3",
         "dock_front_0", "clean_stuck_0", "cleaner_o_in_le_191.6")
CART_ITEMS = ("cart_stop_before_touch", "keepout_body_0", "laps_end")


def _rows(p: Path) -> list[dict]:
    with p.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def _json_lines(text: str) -> list[dict]:
    out = []
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("{"):
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def end_state(robots_rows: list[dict], fleet_rows: list[dict]) -> tuple[bool | None, list[str], dict]:
    """끝에 모든 로봇이 IDLE인가. robots.csv(로봇이 낸 state, 로봇마다 1 s 안 간격)의 로봇마다 마지막 줄이 IDLE이고 그 줄이
    판 끝(가장 늦은 시각)에서 FRESH_S 안이어야 한다. fleet_robots.csv(바뀔 때만 찍음, 판이 IDLE 순간 끝나면 마지막 바뀜이
    빠질 수 있다)는 마지막 fault가 NONE인지만 보고 fsm_state는 기록한다."""
    why, rec = [], {}
    if not robots_rows:
        return None, ["robots.csv empty"], rec
    end_t = max(float(r["time_s"]) for r in robots_rows)
    for robot in ROBOTS:
        mine = [r for r in robots_rows if r["robot"] == robot]
        fl = [r for r in fleet_rows if r["robot"] == robot]
        last = mine[-1] if mine else None
        flast = fl[-1] if fl else None
        rec[robot] = {"state": last and last["state"], "t": last and round(float(last["time_s"]), 3),
                      "fleet_fsm_state": flast and flast["fsm_state"], "fleet_fault": flast and flast["fault"]}
        if last is None:
            why.append(f"{robot}: no robots.csv row")
        elif last["state"] != "IDLE":
            why.append(f"{robot}: ends {last['state']}")
        elif end_t - float(last["time_s"]) > FRESH_S:
            why.append(f"{robot}: last row {end_t - float(last['time_s']):.1f} s before the end")
        if flast is not None and (flast["fault"] or "NONE") != "NONE":
            why.append(f"{robot}: fleet fault {flast['fault']}")
    rec["end_t"] = round(end_t, 3)
    return (not why), why, rec


def dock_front_count(events_rows: list[dict]) -> int:
    return sum(1 for r in events_rows if (r.get("code") or "") == "DOCK_FRONT")


def clean_stuck_record(events_rows: list[dict], robots_rows: list[dict]) -> list[dict]:
    """CLEAN_STUCK마다: 시각, 선 시간(그 자리에서 MOVED_M 넘게 움직일 때까지, 끝까지 안 움직이면 None),
    스스로 풀렸나(움직였고 그 뒤 CLEAN_STUCK이 아닌 청소 사건이 있음)."""
    track = [(float(r["time_s"]), float(r["x"]), float(r["y"])) for r in robots_rows if r["robot"] == CLEANER]
    clean_ev = [(float(r["time_s"]), r["code"]) for r in events_rows
                if r.get("source") == CLEANER and (r.get("code") or "").startswith("CLEAN_")]
    out = []
    for t, code in clean_ev:
        if code != "CLEAN_STUCK":
            continue
        before = [p for p in track if p[0] <= t]
        if not before:
            out.append({"t": round(t, 3), "stand_s": None, "self_resolved": None, "why": "no pose before"})
            continue
        _, x0, y0 = before[-1]
        moved = next((p[0] for p in track if p[0] > t and math.hypot(p[1] - x0, p[2] - y0) > MOVED_M), None)
        later = [c for tt, c in clean_ev if tt > t and c != "CLEAN_STUCK"]
        out.append({"t": round(t, 3), "stand_s": None if moved is None else round(moved - t, 1),
                    "self_resolved": moved is not None and bool(later),
                    "next_clean_event": later[0] if later else None})
    return out


PARAMS_DIFF = re.compile(r"^params diff (\{.*\})\s*$", re.M)


def params_match(params_check: str, want: dict) -> tuple[bool, str, dict | None]:
    """판의 사본이 설치본과 다른 키 · 새 값이 R0 사본(월요일 프로필)의 차이와 같은가."""
    m = PARAMS_DIFF.search(params_check)
    if not m:
        return False, "no 'params diff' line in params_check.txt", None
    got = json.loads(m.group(1))
    want_diff = want.get("diff") or {}
    got_new = {k: v[1] for k, v in got.items()}
    want_new = {k: v[1] for k, v in want_diff.items()}
    if got_new != want_new:
        return False, f"params diff {got_new} != R0 {want_new}", got
    return True, "", got


def combine(items: dict, setup_why: list[str], invalid_why: list[str]) -> str:
    if invalid_why:
        return "INVALID"
    if any(v is False for v in items.values()):
        return "FAIL"
    if setup_why or any(v is None for v in items.values()):
        return "UNDETERMINED"
    return "PASS"


def _run(cmd: list[str]) -> tuple[int, str, str]:
    p = subprocess.run(cmd, capture_output=True, text=True)
    return p.returncode, p.stdout, p.stderr


def judge_run(run: Path, src: Path, want: dict, scene: str | None) -> dict:
    out = {"run": run.name, "scene": scene or "none", "items": {}, "why": [], "setup": [], "invalid": [],
           "record": {}}
    h4 = src / H4_JUDGE
    rc, so, se = _run([sys.executable, str(h4), "--check", str(run)])
    if rc != 0:
        out["invalid"].append(f"h4_judge --check rc={rc}: {(so + se).strip()[-300:]}")
    # 설정 확인(판정 못 함 사유): 월요일 관제 파라미터, 운반 로봇 A3g, 실물 AMCL 값
    try:
        ok, why, got = params_match((run / "params_check.txt").read_text(encoding="utf-8"), want)
    except OSError as e:
        ok, why, got = False, f"params_check.txt: {e}", None
    out["record"]["params_diff"] = got
    if not ok:
        out["setup"].append(why)
    try:
        ctl = json.loads((run / "ctl_probe.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        ctl = {"status": "unread"}
    out["record"]["ctl"] = {"status": ctl.get("status"), "checks": ctl.get("checks"),
                            "vx_max": {r: (v or {}).get("goal_vx_max") for r, v in (ctl.get("robots") or {}).items()}}
    if ctl.get("status") != "ok":
        out["setup"].append(f"goal controller probe {ctl.get('status')}: {ctl.get('checks')}")
    try:
        amcl = json.loads((run / "amcl_params.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        amcl = {}
    out["record"]["amcl_match"] = amcl.get("match")
    if amcl.get("match") is not True:
        out["setup"].append(f"AMCL values not the real ones or not read: {amcl.get('why') or amcl.get('differ')}")
    meta = (run / "run_meta.txt").read_text(encoding="utf-8", errors="replace") if (run / "run_meta.txt").exists() else ""
    wheel = re.search(r"wheel_shape:=(\w+)", meta)
    out["record"]["wheel_shape"] = wheel.group(1) if wheel else "launch default"
    if out["record"]["wheel_shape"] != "real":  # 월요일 설정: 실물 폭 바퀴(launch 줄에 wheel_shape:=real)
        out["setup"].append(f"wheel_shape is {out['record']['wheel_shape']}, not real")
    # H4 원본 판정(한 판)
    rc, so, se = _run([sys.executable, str(h4), str(run)])
    lines = _json_lines(so)
    row = next((x for x in lines if not x.get("summary")), None)
    total = next((x for x in reversed(lines) if x.get("summary")), None)
    if row is None or total is None:
        out["setup"].append(f"h4_judge gave no row/summary (rc={rc}): {se.strip()[-300:]}")
        h4_items, row = {}, {}
    else:
        h4_items = total.get("items") or {}
    items = out["items"]
    items["orders_8_of_8"] = h4_items.get("orders_8_of_8")
    c = (h4_items.get("contact_0_in_meetings"), h4_items.get("whole_run_touch_0"))
    items["contact_0"] = False if False in c else None if None in c else True
    items["pode_fsm_deaths_0"] = h4_items.get("pode_fsm_deaths_0")
    items["clean_stuck_0"] = h4_items.get("clean_stuck_sum_0")
    o_in = row.get("cleaner_o_in_s")
    items["cleaner_o_in_le_191.6"] = None if o_in is None else o_in <= O_IN_BLOCKED_S
    # 끝 상태 · DOCK_FRONT · CLEAN_STUCK 기록
    try:
        robots_rows, fleet_rows = _rows(run / "robots.csv"), _rows(run / "fleet_robots.csv")
        events_rows = _rows(run / "events.csv")
    except (OSError, csv.Error, KeyError) as e:
        robots_rows = fleet_rows = events_rows = None
        out["setup"].append(f"cannot read robots/fleet_robots/events csv: {e}")
    if robots_rows is not None:
        ok, why, rec = end_state(robots_rows, fleet_rows)
        items["all_robots_idle_end"] = ok
        out["record"]["end_state"] = rec
        out["why"] += why
        # events.csv가 비면(사건 기록 없음) DOCK_FRONT 0을 보일 수 없다
        items["dock_front_0"] = None if not events_rows else dock_front_count(events_rows) == 0
        out["record"]["dock_front_rows"] = dock_front_count(events_rows)
        out["record"]["clean_stuck"] = clean_stuck_record(events_rows, robots_rows)
    else:
        items["all_robots_idle_end"] = items["dock_front_0"] = None
    # D2 · D3
    rc, so, se = _run([sys.executable, str(src / DOCK_CHECK), str(run), "--json", str(run / "dock.json")])
    try:
        dock = json.loads((run / "dock.json").read_text(encoding="utf-8"))
        ditems = dock.get("items") or {}
    except (OSError, ValueError):
        dock, ditems = {}, {}
    for k in ("D2", "D3"):
        v = [val for name, val in ditems.items() if name.split(" ")[0] == k]
        items[f"dock_{k}"] = v[0] if len(v) == 1 and isinstance(v[0], bool) else None
    out["record"]["dock"] = dock.get("record")
    # 카트 판
    if scene:
        rc, so, se = _run([sys.executable, str(HERE / "h4_obj_judge.py"), str(run), "--scene", scene,
                           "--json", str(run / "obj.json")])
        try:
            obj = json.loads((run / "obj.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            obj = {"verdict": "tool_error", "why": [f"no obj.json (rc={rc}): {se.strip()[-300:]}"]}
        oi = obj.get("items") or {}
        if obj.get("verdict") == "invalid":
            out["invalid"] += [f"object: {w}" for w in obj.get("why") or []]
        elif obj.get("verdict") not in ("pass", "fail"):
            out["setup"].append(f"object judge {obj.get('verdict')}: {obj.get('why')}")
        a, b = oi.get("a_object_contact_0"), oi.get("b_stop_before")
        items["cart_stop_before_touch"] = False if False in (a, b) else None if None in (a, b) else True
        items["keepout_body_0"] = oi.get("i_keepout_body_0")
        items["laps_end"] = oi.get("e_laps_end")
        f = obj.get("facts") or {}
        out["record"]["object"] = {"verdict": obj.get("verdict"), "items": oi,
                                   "min_gap": [o.get("min_gap") for o in f.get("objects") or []]}
    # 기록만(사용자 목록 밖 · 시간 항목)
    out["record"].update({
        "h4_all_robots_idle_launch_line": h4_items.get("all_robots_idle"),
        "wall_shelf_gap_m": row.get("wall_shelf_gap_m"), "wall_shelf_item": h4_items.get("wall_shelf_gap_over_0"),
        "met": row.get("met"), "q2_gap_m": row.get("q2_gap_m"),
        "meeting_gap_item": h4_items.get("meeting_gap_over_0.034"),
        "whole_run_min_gap_m": (row.get("whole_run_touch") or {}).get("min_gap_m"),
        "cleaner_o_in_s": o_in, "orders_shipped": row.get("orders_shipped"), "rtf": row.get("rtf"),
        "clean_stuck_n": row.get("clean_stuck")})
    out["verdict"] = combine(items, out["setup"], out["invalid"])
    return out


def scene_verdict(runs: dict[int, dict], numbers: tuple) -> dict:
    got = {n: runs.get(n, {}).get("verdict", "MISSING") for n in numbers}
    v = list(got.values())
    decision = "FAIL" if "FAIL" in v else "PASS" if all(x == "PASS" for x in v) else "UNDETERMINED"
    return {"decision": decision, "runs": got}


def final(h4: Path) -> dict:
    runs = {}
    for d in sorted(h4.glob("*_on")):
        try:
            runs[int(d.name.split("_")[0])] = json.loads((d / "fh4.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pass
    return {"plain": scene_verdict(runs, PLAIN), "cart": scene_verdict(runs, CART),
            "reasons": {n: [k for k, v in r.get("items", {}).items() if v is False] for n, r in runs.items()}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("run", type=Path)
    r.add_argument("--src", type=Path, required=True)
    r.add_argument("--want", type=Path, required=True)
    r.add_argument("--scene", choices=("s2",))
    r.add_argument("--json", type=Path)
    f = sub.add_parser("final")
    f.add_argument("h4", type=Path)
    f.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    if a.cmd == "run":
        want = json.loads(a.want.read_text(encoding="utf-8"))
        out = judge_run(a.run, a.src, want, a.scene)
        code = {"PASS": 0, "FAIL": 4, "UNDETERMINED": 3, "INVALID": 5}[out["verdict"]]
    else:
        out = final(a.h4)
        ds = (out["plain"]["decision"], out["cart"]["decision"])
        code = 4 if "FAIL" in ds else 0 if ds == ("PASS", "PASS") else 3
    text = json.dumps(out, ensure_ascii=False)
    print(text)
    if a.json:
        a.json.write_text(text + "\n", encoding="utf-8")
    return code


if __name__ == "__main__":
    sys.exit(main())
