#!/usr/bin/env python3
"""마지막 H4 판정(창 2, 사용자 12-13 18:30 지시 C). 기준은 README 2절(판 전에 적음).

  fh4_judge.py run <판 폴더> --src <빌드 소스 트리> --want <R0 params_check.json> [--scene s2] [--json out]
      한 판 → JSON {"verdict": PASS | FAIL | UNDETERMINED | INVALID, "items": {...}, "why": [...], "record": {...}}
      끝 코드 0 PASS, 4 FAIL, 3 UNDETERMINED, 5 INVALID(다시 돌 판), 2 사용법
      --scene dock: 마커 도킹 미리 보기 판(사용자 12-13 23:45). 관제 사본은 월요일 사본에서 dock_front만 true.
        DOCK_FRONT 0 대신 D1, 그리고 DOCK_EXIT_PLAN_FAIL마다 그 뒤 고정 길로 도크를 떠났나를 본다
  fh4_judge.py final <판 뿌리>/h4 [--json out]
      장애물 없는 판(1 ~ 3_on) · 카트 판(4 ~ 5_on) · 도킹 판(6 ~ 7_on)의 장면 판정
      → 끝 코드는 앞의 둘(마지막 H4 C)로만: 0 둘 다 PASS, 4 FAIL 있음, 3 그 밖. 도킹 판 판정은 따로 적는다

숫자는 빌드 소스 트리의 원본 도구가 낸다(고치지 않고 그 자리에서 돈다):
  h4_judge.py(results/2026-12-11/narrow_gap_costmap/scripts/h4): --check(무효), 판 행 · 항목
  dock_check.py(results/2026-12-11/team_dev_sync/g4): D2 · D3(도킹 판은 D1도)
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
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"  # 월요일 운반 로봇 goal controller(demo_1214.conf NAV_CTL=a3g)
O_IN_DIR = Path("results/2026-12-02/cleaner_h4/gz")  # 원본 o_in_wait.py(빌드 소스 트리)
CART_END_TOL_S = 3.0     # 카트 기록이 판 끝에서 이 안까지 있어야 "판 끝까지 둠"
O_IN_STEP_S = 1.0        # 청소 로봇 상태 표본 사이가 이보다 길면 그 사이는 "보지 못한 시간"으로 센다(평소 약 0.2 s)
O_IN_MIN_S = 3.0         # 원본 o_in_wait.MIN_S: 이보다 짧게 선 구간은 원본이 버린다
CLEAN_AVOID_LINE = re.compile(r"^params clean_avoid (\S+)\s*$", re.M)
DOCK_FRONT_LINE = re.compile(r"^params dock_front (\S+)\s*$", re.M)
O_IN_BLOCKED_S = 191.6   # 사용자 12-13 18:30: 청소 로봇이 O_IN 앞에 이보다 오래 서 있으면 막힘
FRESH_S = 5.0            # 끝 상태로 볼 robots.csv 줄은 판 끝에서 이 안
MOVED_M = 0.05           # CLEAN_STUCK 뒤 이만큼 움직이면 "움직임"
PLAIN = (1, 2, 3)
CART = (4, 5)
DOCK = (6, 7)
# 판정 항목(README 2절). 값 True 지킴 · False 못 지킴 · None 판정 못 함
ITEMS = ("orders_8_of_8", "contact_0", "all_robots_idle_end", "pode_fsm_deaths_0", "dock_D2", "dock_D3",
         "dock_front_0", "clean_stuck_0", "cleaner_o_in_le_191.6")
CART_ITEMS = ("cart_stop_before_touch", "keepout_body_0", "laps_end")
DOCK_ITEMS = ("dock_D1", "dock_exit_fixed_after_plan_fail")  # 도킹 판은 dock_front_0 대신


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


def end_state(robots_rows: list[dict], fleet_rows: list[dict],
              events_rows: list[dict] | None = None) -> tuple[bool | None, list[str], dict]:
    """끝에 모든 로봇이 IDLE인가. robots.csv(로봇이 낸 state, 로봇마다 1 s 안 간격)의 로봇마다 마지막 줄이 IDLE이고 그 줄이
    판 끝(가장 늦은 시각)에서 FRESH_S 안이어야 한다. fleet_robots.csv(바뀔 때만 찍음, 판이 IDLE 순간 끝나면 마지막 바뀜이
    빠질 수 있다)는 마지막 fault가 NONE인지만 보고 fsm_state는 기록한다.
    청소 로봇만 예외 하나(12-14 마지막 H4 1판): 판은 청소 로봇의 CLEAN_LAPS_END(바퀴를 다 돌고 주차 칸에 섬) 순간 끝나므로
    robots.csv가 그 뒤 IDLE 줄을 놓칠 수 있다. 마지막 줄이 IDLE이 아니어도 그 줄 뒤에(같은 시각 포함) 그 로봇의
    CLEAN_LAPS_END가 FRESH_S 안에 있고, 그것이 그 로봇의 마지막 사건이며(뒤에 새 바퀴 등이 없음) 판 끝(사건 기록 포함)에서
    FRESH_S 안이면 IDLE로 보고 idle_by에 적는다. 운반 로봇에는 이 예외가 없다."""
    why, rec = [], {}
    if not robots_rows:
        return None, ["robots.csv empty"], rec
    # 판 끝은 robots.csv와 사건 기록 가운데 늦은 쪽(사건만 늦게 남은 판에서 오래된 줄을 최신으로 보지 않게)
    end_t = max([float(r["time_s"]) for r in robots_rows]
                + [float(e["time_s"]) for e in (events_rows or []) if e.get("time_s")])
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
            mine_ev = [e for e in (events_rows or []) if e.get("source") == robot]
            tail = mine_ev[-1] if mine_ev else None
            # 그 로봇의 마지막 사건이 CLEAN_LAPS_END이고, 마지막 줄 바로 뒤(FRESH_S 안)이며 판 끝에서 FRESH_S 안
            laps = ([float(tail["time_s"])] if tail is not None and tail.get("code") == "CLEAN_LAPS_END"
                    and 0.0 <= float(tail["time_s"]) - float(last["time_s"]) <= FRESH_S
                    and end_t - float(tail["time_s"]) <= FRESH_S else [])
            if robot == CLEANER and laps:
                rec[robot]["idle_by"] = (f"CLEAN_LAPS_END at {laps[-1]:.3f} (robots.csv last row {last['state']} "
                                         f"at {float(last['time_s']):.3f})")
            else:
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
        later = [(tt, c) for tt, c in clean_ev if tt > t and c != "CLEAN_STUCK"]
        # 기록만: 움직였고 다음 청소 사건이 CLEAN_STUCK이 아님. 읽는 사람이 사건 이름과 두 시각으로 뜻을 판단한다
        out.append({"t": round(t, 3), "stand_s": None if moved is None else round(moved - t, 1),
                    "moved_t": None if moved is None else round(moved, 3),
                    "self_resolved": moved is not None and bool(later),
                    "next_clean_event": later[0][1] if later else None,
                    "next_clean_event_t": round(later[0][0], 3) if later else None})
    return out


PARAMS_DIFF = re.compile(r"^params diff (\{.*\})\s*$", re.M)


def params_match(params_check: str, want: dict, scene: str | None = None) -> tuple[bool, str, dict | None]:
    """판의 사본이 설치본과 다른 키 · 새 값이 R0 사본(월요일 프로필)의 차이와 같은가.
    도킹 판은 dock_front만 빼고 같아야 한다(dock_front 값은 dock_front_ok가 본다)."""
    m = PARAMS_DIFF.search(params_check)
    if not m:
        return False, "no 'params diff' line in params_check.txt", None
    got = json.loads(m.group(1))
    want_diff = want.get("diff") or {}
    got_new = {k: v[1] for k, v in got.items()}
    want_new = {k: v[1] for k, v in want_diff.items()}
    if scene == "dock":
        got_new.pop("dock_front", None)
        want_new.pop("dock_front", None)
    if got_new != want_new:
        return False, f"params diff {got_new} != R0 {want_new}", got
    return True, "", got


def dock_front_ok(params_check: str, scene: str | None) -> tuple[bool, str]:
    """판이 실제로 읽은 사본의 dock_front 값(run_fh4.sh가 찍은 "params dock_front <값>"): 도킹 판은 True, 그 밖은 False."""
    m = DOCK_FRONT_LINE.search(params_check)
    if not m:
        return False, "no 'params dock_front' line in params_check.txt"
    want = "True" if scene == "dock" else "False"
    if m.group(1) != want:
        return False, f"dock_front should be {want} for scene {scene or 'none'}, the run's params copy loads {m.group(1)}"
    return True, ""


def dock_exit_check(record: list[dict]) -> tuple[bool, list[dict]]:
    """DOCK_EXIT_PLAN_FAIL마다(관제 기록 순서): 그 로봇의 다음 DOCK_EXIT_REOPENED가 "left <도크>"(도크를 떠나서 다시 엶)이고,
    사건부터 그 다시 열림까지 그 로봇에게 보낸 새 MoveOrderCmd(stitch_node 없음 = 지금 자리에서 시작하는 명령)가 하나 이상이며
    그 모두의 첫 다리가 고정 길(nav_goal 아님)인가. 이어 붙인 명령(stitch_node 있음)은 출구 다리가 아니라 보지 않는다.
    사건이 없으면 지킴."""
    out = []
    for i, r in enumerate(record):
        if r.get("out") != "EventOut" or r.get("code") != "DOCK_EXIT_PLAN_FAIL":
            continue
        robot, t = r.get("robot"), float(r.get("t", 0))
        rec = {"t": t, "robot": robot, "detail": r.get("detail"), "fresh_orders": [], "reopened": None,
               "left_dock": False}
        for x in record[i + 1:]:
            if x.get("robot") != robot or float(x.get("t", 0)) < t:
                continue
            if x.get("out") == "EventOut" and x.get("code") in ("DOCK_EXIT_REOPENED", "DOCK_EXIT_PLAN_FAIL"):
                if x.get("code") == "DOCK_EXIT_REOPENED":
                    rec["reopened"] = x.get("detail")
                    rec["left_dock"] = " left " in f" {x.get('detail') or ''}"
                break
            if x.get("out") == "MoveOrderCmd" and not x.get("stitch_node") and x.get("base"):
                rec["fresh_orders"].append([x["base"][0].get("mode"), x["base"][0].get("end_node")])
        out.append(rec)
    ok = all(x["left_dock"] and x["fresh_orders"] and all(m != "nav_goal" for m, _ in x["fresh_orders"]) for x in out)
    return ok, out


def clean_avoid_ok(params_check: str, mode: str) -> tuple[bool, str]:
    """판이 실제로 읽은 사본의 clean_avoid 값(run_fh4.sh가 load_params로 찍은 "params clean_avoid <값>")이 기대와 같은가.
    on: True. off: False, 또는 빌드에 키가 없음(MISSING)."""
    m = CLEAN_AVOID_LINE.search(params_check)
    if not m:
        return False, "no 'params clean_avoid' line in params_check.txt"
    val = m.group(1)
    if mode == "on" and val != "True":
        return False, f"clean_avoid should be on, the run's params copy loads {val}"
    if mode == "off" and val not in ("False", "MISSING"):
        return False, f"clean_avoid should be off, the run's params copy loads {val}"
    return True, ""


def cart_held(mover: list[dict], end_t: float | None) -> tuple[bool | None, str, dict]:
    """카트를 놓은 뒤 판 끝(시뮬 시각, judge_run이 robots.csv 끝과 물체 판정기의 참 자세 창 끝 가운데 늦은 것)까지 두었나:
    놓임(ok 놓기, 또는 놓기 요청 뒤 모델 기록: create 답이 늦어 ok false로 적혀도 생길 수 있다, ca_judge.object_state),
    판 끝 CART_END_TOL_S 앞에 remove · end 기록 없음, 마지막 model 기록이 판 끝 CART_END_TOL_S 안."""
    tries = [float(r["t"]) for r in mover if r.get("ev") == "place"]
    models = [float(r["t"]) for r in mover if r.get("ev") == "model" and tries and float(r["t"]) >= tries[0]]
    place = [r for r in mover if r.get("ev") == "place" and (r.get("ok") or models)]
    early = [r for r in mover if r.get("ev") in ("remove", "end") and end_t is not None
             and float(r.get("t", 0)) < end_t - CART_END_TOL_S]
    rec = {"placed_t": place[0].get("t") if place else None, "last_model_t": max(models) if models else None,
           "early_end": [(r.get("ev"), r.get("t"), r.get("why")) for r in early]}
    if end_t is None:
        return None, "run end unknown", rec
    if not place:
        return False, "cart never placed", rec
    if early:
        return False, f"cart removed or mover ended before the run end ({end_t}): {rec['early_end']}", rec
    if not models or max(models) < end_t - CART_END_TOL_S:
        return False, f"last cart pose record {rec['last_model_t']} more than {CART_END_TOL_S} s before the run end {end_t}", rec
    return True, "", rec


def o_in_whole_run(src: Path, run: Path) -> tuple[float | None, list, int]:
    """원본 o_in_wait.cleaner_wait_s를 판 끝까지(until 없음). (합 초, 구간, 청소 로봇 상태 표본 수)."""
    sys.path.insert(0, str(src / O_IN_DIR))
    try:
        import o_in_wait
    finally:
        sys.path.pop(0)
    rec = [json.loads(x) for x in (run / "fleet_record.jsonl").read_text(encoding="utf-8").splitlines()
           if x.startswith("{")]
    cleaners = set(rec[0].get("cleaners") or [CLEANER]) if rec else {CLEANER}
    rec = [r for r in rec if "t" in r]
    times = [float(r["t"]) for r in rec if r.get("in") == "on_robot_state" and r["args"][0] in cleaners]
    total, parts = o_in_wait.cleaner_wait_s(rec, cleaners, until=float("inf"))
    cover = {"samples": len(times), "first_sample_t": times[0] if times else None,
             "last_sample_t": times[-1] if times else None,
             "record_first_t": float(rec[0]["t"]) if rec else None, "record_last_t": float(rec[-1]["t"]) if rec else None,
             "times": times}
    return total, parts, cover


def o_in_unobserved(times: list[float], run_start: float | None, run_end: float | None) -> float | None:
    """판 안에서 청소 로봇 상태를 보지 못한 시간의 상한: 판 시작 → 첫 표본, 표본 사이, 마지막 표본 → 판 끝 가운데
    O_IN_STEP_S 넘는 구간마다 그 길이와 양옆 O_IN_MIN_S씩(원본이 버린 짧은 정지가 그 구간과 이어져 셀 만큼 길어질 수 있다,
    Codex 4회차 · 사용자 12-13 (가)). 판 시작 · 끝은 관제 기록과 robots.csv(시나리오 모니터, 따로 쓰는 파일) 가운데 바깥쪽.
    원본이 이미 정지로 센 빈틈도 다시 더하므로 상한은 보수적이다(기준을 지킨 판이 판정 못 함이 될 수는 있어도 거짓 합격은 없다).
    표본이 둘 미만이면 None."""
    if len(times) < 2 or run_start is None or run_end is None:
        return None
    spans = [times[0] - run_start] + [b - a for a, b in zip(times, times[1:])] + [run_end - times[-1]]
    spans = [g for g in spans if g > O_IN_STEP_S]
    return round(sum(spans) + 2 * O_IN_MIN_S * len(spans), 3)


def o_in_item(orig: float | None, whole: float | None, unobserved: float | None) -> bool | None:
    """O_IN 막힘 항목. 원본 값(245 s까지)이나 판 끝까지 센 값이 191.6 s를 넘으면 실패. 아니면 보지 못한 시간을 모두
    O_IN 앞에 서 있었다고 쳐도(판 끝까지 센 값 + 보지 못한 시간) 191.6 s 이하일 때만 합격, 넘으면 판정 못 함."""
    if orig is None or whole is None:
        return None
    if orig > O_IN_BLOCKED_S or whole > O_IN_BLOCKED_S:
        return False
    if unobserved is None or whole + unobserved > O_IN_BLOCKED_S:
        return None
    return True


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


def judge_run(run: Path, src: Path, want: dict, scene: str | None, clean_avoid: str) -> dict:
    out = {"run": run.name, "scene": scene or "none", "items": {}, "why": [], "setup": [], "invalid": [],
           "record": {}}
    h4 = src / H4_JUDGE
    rc, so, se = _run([sys.executable, str(h4), "--check", str(run)])
    if rc != 0:
        out["invalid"].append(f"h4_judge --check rc={rc}: {(so + se).strip()[-300:]}")
    # 설정 확인(판정 못 함 사유): 월요일 관제 파라미터, 운반 로봇 A3g, 실물 AMCL 값
    try:
        ok, why, got = params_match((run / "params_check.txt").read_text(encoding="utf-8"), want, scene)
    except OSError as e:
        ok, why, got = False, f"params_check.txt: {e}", None
    out["record"]["params_diff"] = got
    if not ok:
        out["setup"].append(why)
    try:
        pc_text = (run / "params_check.txt").read_text(encoding="utf-8")
    except OSError:
        pc_text = ""
    ok, why = clean_avoid_ok(pc_text, clean_avoid)
    out["record"]["clean_avoid_expected"] = clean_avoid
    if not ok:
        out["setup"].append(why)
    ok, why = dock_front_ok(pc_text, scene)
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
    if ctl.get("goal") != A3G:
        out["setup"].append(f"goal controller probed is {ctl.get('goal')}, not {A3G}")
    # AMCL: 세 로봇 모두 실물 값(z_hit · z_rand). pode3은 판 폴더, 운반 로봇은 amcl_<로봇>/ 아래(run_fh4.sh)
    out["record"]["amcl_match"] = {}
    for robot, path in (("pode3", run / "amcl_params.json"), ("pode1", run / "amcl_pode1" / "amcl_params.json"),
                        ("pode2", run / "amcl_pode2" / "amcl_params.json")):
        try:
            amcl = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            amcl = {}
        out["record"]["amcl_match"][robot] = amcl.get("match")
        if amcl.get("match") is not True or amcl.get("node") != f"/{robot}/amcl":
            out["setup"].append(f"{robot} AMCL values not the real ones or not read: "
                                f"{amcl.get('node')} {amcl.get('why') or amcl.get('differ')}")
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
    o_in = row.get("cleaner_o_in_s")  # 원본: 시뮬 245 s까지
    try:
        whole, parts, cover = o_in_whole_run(src, run)
    except (OSError, ValueError, KeyError, IndexError, ImportError) as e:
        whole, parts, cover = None, [], {"samples": 0}
        out["setup"].append(f"O_IN whole-run count failed: {e!r}")
    # 판 시작 · 끝: 관제 기록과 robots.csv(시나리오 모니터) 가운데 바깥쪽(같은 시뮬 시계)
    try:
        rt = [float(r["time_s"]) for r in _rows(run / "robots.csv")]
    except (OSError, ValueError, KeyError):
        rt = []
    starts = [x for x in (cover.get("record_first_t"), min(rt, default=None)) if x is not None]
    ends = [x for x in (cover.get("record_last_t"), max(rt, default=None)) if x is not None]
    unobs = o_in_unobserved(cover.get("times") or [], min(starts, default=None), max(ends, default=None))
    cover.pop("times", None)
    out["record"]["cleaner_o_in_whole_run"] = {"s": whole, "parts": parts, "unobserved_s": unobs, **cover}
    items["cleaner_o_in_le_191.6"] = o_in_item(o_in, whole, unobs)
    # 끝 상태 · DOCK_FRONT · CLEAN_STUCK 기록
    try:
        robots_rows, fleet_rows = _rows(run / "robots.csv"), _rows(run / "fleet_robots.csv")
        events_rows = _rows(run / "events.csv")
    except (OSError, csv.Error, KeyError) as e:
        robots_rows = fleet_rows = events_rows = None
        out["setup"].append(f"cannot read robots/fleet_robots/events csv: {e}")
    if robots_rows is not None:
        ok, why, rec = end_state(robots_rows, fleet_rows, events_rows)
        items["all_robots_idle_end"] = ok
        out["record"]["end_state"] = rec
        out["why"] += why
        # events.csv가 비면(사건 기록 없음) DOCK_FRONT 0을 보일 수 없다
        if scene != "dock":
            items["dock_front_0"] = None if not events_rows else dock_front_count(events_rows) == 0
        out["record"]["dock_front_rows"] = dock_front_count(events_rows)
        out["record"]["clean_stuck"] = clean_stuck_record(events_rows, robots_rows)
    else:
        items["all_robots_idle_end"] = None
        if scene != "dock":
            items["dock_front_0"] = None
    # D2 · D3(지난 판정의 dock.json을 읽지 않게 지우고 다시 쓴다)
    (run / "dock.json").unlink(missing_ok=True)
    rc, so, se = _run([sys.executable, str(src / DOCK_CHECK), str(run), "--json", str(run / "dock.json")])
    try:
        dock = json.loads((run / "dock.json").read_text(encoding="utf-8"))
        ditems = dock.get("items") or {}
    except (OSError, ValueError):
        dock, ditems = {}, {}
    for k in ("D1", "D2", "D3") if scene == "dock" else ("D2", "D3"):
        v = [val for name, val in ditems.items() if name.split(" ")[0] == k]
        items[f"dock_{k}"] = v[0] if len(v) == 1 and isinstance(v[0], bool) else None
    out["record"]["dock"] = dock.get("record")
    if scene == "dock":
        # 도크 출구 계획 실패(dock_exit_replan) 뒤 고정 길로 떠났나
        try:
            fr = _json_lines((run / "fleet_record.jsonl").read_text(encoding="utf-8"))
        except OSError:
            fr = None
        if fr:
            ok, rec = dock_exit_check(fr)
            items["dock_exit_fixed_after_plan_fail"] = ok
            out["record"]["dock_exit_plan_fail"] = rec
        else:
            items["dock_exit_fixed_after_plan_fail"] = None
            out["setup"].append("no fleet_record.jsonl for the dock exit check")
    # 카트 판
    if scene == "s2":
        (run / "obj.json").unlink(missing_ok=True)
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
        # 카트를 판 끝까지 두었나(못 두었으면 카트 장면이 아니므로 무효, 판정 못 함이면 설정 사유)
        try:
            mover = [json.loads(x) for x in (run / "ca_mover.jsonl").read_text(encoding="utf-8").splitlines()
                     if x.strip()]
        except (OSError, ValueError):
            mover = []
        # 판 끝: robots.csv 끝과 물체 판정기의 참 자세 창 끝(참 자세 · 사건 · mover 기록 가운데 가장 늦은 것) 가운데 늦은 것
        ends = [(out["record"].get("end_state") or {}).get("end_t"), ((f.get("truth_window") or [None, None])[1])]
        ends = [float(e) for e in ends if isinstance(e, (int, float))]
        end_t = max(ends) if ends else None
        out["record"]["cart_run_end_t"] = end_t
        held, why, rec = cart_held(mover, end_t)
        out["record"]["cart_held"] = rec
        if held is False:
            out["invalid"].append(f"cart not held to the end: {why}")
        elif held is None:
            out["setup"].append(f"cart hold unknown: {why}")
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
    return {"plain": scene_verdict(runs, PLAIN), "cart": scene_verdict(runs, CART), "dock": scene_verdict(runs, DOCK),
            "reasons": {n: [k for k, v in r.get("items", {}).items() if v is False] for n, r in runs.items()}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("run", type=Path)
    r.add_argument("--src", type=Path, required=True)
    r.add_argument("--want", type=Path, required=True)
    r.add_argument("--scene", choices=("s2", "dock"))
    r.add_argument("--clean-avoid", choices=("on", "off"), required=True,
                   help="월요일 프로필이 clean_avoid를 켜야 하나(창 1 A3 합격으로 release · 프로필에 들어감)")
    r.add_argument("--json", type=Path)
    f = sub.add_parser("final")
    f.add_argument("h4", type=Path)
    f.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    if a.cmd == "run":
        want = json.loads(a.want.read_text(encoding="utf-8"))
        out = judge_run(a.run, a.src, want, a.scene, a.clean_avoid)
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
