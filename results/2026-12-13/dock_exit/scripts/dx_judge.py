#!/usr/bin/env python3
"""dock_exit_replan Gazebo 판의 더한 항목(사용자 12-13 16:05 지시 3): 끝에 모든 로봇이 IDLE인가, DOCK_EXIT_PLAN_FAIL이 났으면
그 뒤 고정 길로 나갔는가.

  dx_judge.py <판 폴더>   → JSON {"reasons": [...], "undetermined": null 또는 까닭, "record": {...}}, 끝 코드 0(판정함), 2(도구 오류)

끝 상태: ROBOTS(pode1 ~ 3)와 두 파일에 나온 pode 로봇 모두가 robots.csv(time_s, robot, x, y, state)에 있고, 마지막 줄의 state가
IDLE이며 그 줄이 판 끝(robots.csv의 가장 늦은 시각)에서 FRESH_S 안이다. fleet_robots.csv의 그 로봇 마지막 줄은 fsm_state IDLE ·
fault NONE이다(fleet_robots.csv는 바뀔 때만 찍으므로 시각은 보지 않는다). 키트 rel_gz_judge의 "1 all robots IDLE"은 시작 전
wait_ready가 찍는 줄을 보므로 끝 상태가 아니다(Codex 12-13 지적). robots.csv가 없으면 판정 못 함.

events.csv(time_s, level, source, code, detail)에서 DOCK_EXIT_PLAN_FAIL마다 같은 로봇의 다음 사건을 본다:
  - 다음 ZONE_GRANTED가 고정 출구 W -> W_X의 구역 J_E를 지난다(급행 쪽으로 나감)
  - 그 뒤(허가보다 늦게) DOCK_EXIT_REOPENED "... left W"가 온다(도크 노드를 떠남)
  - 그 사이 그 로봇의 ZONE_MARKED_BLOCKED가 없다(둘레 이음을 표시하지 않음)
  - robots.csv 궤적이 실패 뒤 W_X(0.15 m 안)를 지나 O_X(0.15 m 안)에 닿고, 그때까지 M_E 0.12 m 안에 들지 않는다(실제로 고정 길
    W -> W_X -> O_X로 감. W_X에서 이어지는 이음은 급행 W_X -> O_X뿐이다). M_E는 W -> W_X 직선에서 0.22 m 떨어져 있다.
  사건과 궤적은 실패 시각부터 같은 로봇의 다음 DOCK_EXIT_PLAN_FAIL 전까지만 본다(한 번의 출구로 두 실패를 채우지 않게).
DOCK_EXIT_PLAN_FAIL이 없으면 이 네 항목은 해당 없음(기록에 not_triggered)이다.
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

# v7 노드(fleet_map 지도 값). 판에서 보고하는 자리는 시뮬 AMCL 값이다
W_X, M_E, O_X = (1.8028, 0.8446), (1.645, 0.55), (0.71, 0.882)
NEAR_W_X, NEAR_M_E, NEAR_O_X = 0.15, 0.12, 0.15
ROBOTS = ("pode1", "pode2", "pode3")
FRESH_S = 5.0  # 판 끝에서 이만큼 안의 줄이어야 끝 상태로 본다(robots.csv는 로봇마다 1 s 안 간격으로 찍힌다)


def _read(path: Path) -> list[dict]:
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def _near(row: dict, node: tuple[float, float], r: float) -> bool:
    return (float(row["x"]) - node[0]) ** 2 + (float(row["y"]) - node[1]) ** 2 <= r * r


def _took_fixed_exit(track: list[dict], t0: float, t1: float) -> bool:
    """(t0, t1) 궤적이 M_E 0.12 m 안에 들지 않고 W_X를 지나 O_X에 닿았나."""
    past_w_x = False
    for row in track:
        t = float(row["time_s"])
        if t <= t0:
            continue
        if t >= t1 or _near(row, M_E, NEAR_M_E):
            return False
        past_w_x = past_w_x or _near(row, W_X, NEAR_W_X)
        if past_w_x and _near(row, O_X, NEAR_O_X):
            return True
    return False


def judge(run: Path) -> dict:
    out = {"reasons": [], "undetermined": None, "record": {}}
    try:
        rows = _read(run / "events.csv")
        poses = _read(run / "robots.csv")
        fleet = _read(run / "fleet_robots.csv")
    except (OSError, csv.Error) as e:
        out["undetermined"] = f"no readable events.csv/robots.csv/fleet_robots.csv: {e}"
        return out
    tracks: dict[str, list[dict]] = {}
    for row in poses:
        tracks.setdefault(row["robot"], []).append(row)
    if not tracks:
        out["undetermined"] = "robots.csv has no rows"
        return out
    last_fleet = {row["robot"]: row for row in fleet}
    end_t = max(float(row["time_s"]) for row in poses)
    out["record"]["end"] = {}
    for robot in sorted(set(ROBOTS) | set(tracks) | {r for r in last_fleet if r.startswith("pode")}):
        last = (tracks.get(robot) or [{}])[-1]
        st, t = last.get("state"), float(last.get("time_s", "nan"))
        fr = last_fleet.get(robot) or {}
        out["record"]["end"][robot] = {"state": st, "t": t, "fsm_state": fr.get("fsm_state"), "fault": fr.get("fault")}
        if st != "IDLE" or fr.get("fsm_state") != "IDLE" or fr.get("fault") != "NONE":
            out["reasons"].append(f"end_not_idle:{robot}({st}, {fr.get('fsm_state')}, {fr.get('fault')})")
        elif not end_t - t <= FRESH_S:
            out["reasons"].append(f"end_stale:{robot}(last row {t:.1f} s, run end {end_t:.1f} s)")
    fails = [i for i, r in enumerate(rows) if r.get("code") == "DOCK_EXIT_PLAN_FAIL"]
    rec = out["record"]
    rec["dock_exit_plan_fail"] = [{"t": rows[i]["time_s"], "robot": rows[i]["source"], "detail": rows[i]["detail"]}
                                  for i in fails]
    rec["not_triggered"] = not fails
    rec["fixed_exit_marked"] = sum(1 for r in rows if r.get("code") == "ZONE_MARKED_BLOCKED"
                                   and "W->W_X" in (r.get("detail") or ""))
    rec["dock_exit_reopened"] = [{"t": r["time_s"], "robot": r["source"], "detail": r["detail"]}
                                 for r in rows if r.get("code") == "DOCK_EXIT_REOPENED"]
    for n, i in enumerate(fails, 1):
        robot = rows[i]["source"]
        later = []
        for r in rows[i + 1:]:
            if r.get("source") != robot:
                continue
            if r.get("code") == "DOCK_EXIT_PLAN_FAIL":
                break
            later.append(r)
        nxt = next((rows[k] for k in fails if k > i and rows[k]["source"] == robot), None)
        t1 = float(nxt["time_s"]) if nxt is not None else float("inf")
        grant = next((r for r in later if r.get("code") == "ZONE_GRANTED"), None)
        reopen = next((k for k, r in enumerate(later) if r.get("code") == "DOCK_EXIT_REOPENED"), None)
        if grant is None or "J_E" not in (grant.get("detail") or "").split(" to ")[0].split("+"):
            out["reasons"].append(f"dx:{n}:{robot}:next_grant_not_fixed_exit({grant and grant.get('detail')})")
        if reopen is None or not later[reopen]["detail"].endswith("left W"):
            out["reasons"].append(f"dx:{n}:{robot}:did_not_leave_W")
        elif grant is not None and later.index(grant) > reopen:
            out["reasons"].append(f"dx:{n}:{robot}:reopened_before_fixed_exit_grant")
        upto = later[:reopen] if reopen is not None else later
        if any(r.get("code") == "ZONE_MARKED_BLOCKED" for r in upto):
            out["reasons"].append(f"dx:{n}:{robot}:marked_before_leaving")
        if not _took_fixed_exit(tracks.get(robot, []), float(rows[i]["time_s"]), t1):
            out["reasons"].append(f"dx:{n}:{robot}:did_not_take_fixed_exit")
    return out


if __name__ == "__main__":
    try:
        print(json.dumps(judge(Path(sys.argv[1])), ensure_ascii=False))
    except Exception as e:  # 도구 오류는 판정 불가로
        print(json.dumps({"error": repr(e)}))
        sys.exit(2)
