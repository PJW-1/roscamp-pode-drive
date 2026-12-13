#!/usr/bin/env python3
"""마지막 H4 판 중에 로봇마다 Nav2 goal controller 설정을 읽는다(창 2, 사용자 12-13 18:30 지시 C "운반 로봇 Nav2 goal을 A3g로").

    python3 ctl_probe.py --out <판 폴더> --goal <블록 이름> [--carriers pode1,pode2] [--cleaners pode3] [--wait-s 300]
    python3 ctl_probe.py --status <판 폴더>/ctl_probe.json     # ok · bad · unread를 찍는다(끝 코드 0 · 4 · 3)

판 셸 환경(ROS_DOMAIN_ID 등)에서 돈다. 로봇마다
  /<r>/controller_server: controller_plugins, <goal>.plugin, <goal>.vx_max
  /<r>/bt_navigator: default_nav_to_pose_bt_xml → 그 파일(같은 PC의 /tmp 사본)에서 default_controller="..." 값 모두
를 읽어 ctl_probe.json에 적는다. 판정(ok):
  운반 로봇: controller_plugins 끝이 goal, <goal>.plugin이 비지 않음, 트리의 default_controller에 goal이 꼭 한 번 있고
            "FollowPathGoal"은 없음(nav2.launch.py BtXml이 FollowPathGoal 기본값 하나만 goal로 바꾼다)
  청소 로봇: controller_plugins와 트리 어디에도 goal이 없음(gz.launch.py가 cleaners에는 goal_controller를 넘기지 않는다),
            트리가 길 유지 없는 기본 트리(PLAIN_TREE, cleaner_plan_keep:=false)
못 읽은 것이 있으면 unread(판정 못 함)다.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import time
from pathlib import Path

SELECTOR = re.compile(r'default_controller="([^"]*)"')
BASE_GOAL = "FollowPathGoal"
# 길 유지를 끈 청소 로봇(cleaner_plan_keep:=false)은 nav2.launch.py BT_DEFAULT 트리를 그대로 쓴다(길 유지 트리는 ..._keep.xml)
PLAIN_TREE = "navigate_to_pose_w_replanning_and_recovery_goal.xml"


def tree_defaults(text: str) -> list[str]:
    return SELECTOR.findall(text)


def check_robot(rec: dict, goal: str, carrier: bool) -> tuple[bool | None, str]:
    """rec: read_robot()가 만든 것. (True 맞음 · False 틀림 · None 못 읽음, 까닭)."""
    plugins = rec.get("controller_plugins")
    defaults = rec.get("tree_defaults")
    if plugins is None or defaults is None:
        return None, rec.get("why") or "not read"
    plugins = list(plugins)
    if carrier:
        if not plugins or plugins[-1] != goal:
            return False, f"controller_plugins {plugins} does not end with {goal}"
        if not rec.get("goal_plugin"):
            return False, f"{goal}.plugin is not set"
        if defaults.count(goal) != 1 or BASE_GOAL in defaults:
            return False, f"tree default controllers {defaults}: want {goal} once and no {BASE_GOAL}"
        return True, ""
    if goal in plugins or goal in defaults:
        return False, f"cleaner has {goal} (plugins {plugins}, tree {defaults})"
    if Path(str(rec.get("tree"))).name != PLAIN_TREE:
        return False, f"cleaner tree {rec.get('tree')} is not the plain {PLAIN_TREE} (plan keep not off?)"
    return True, ""


def verdict(robots: dict, goal: str, carriers: list[str], cleaners: list[str]) -> dict:
    checks = {}
    for r in carriers + cleaners:
        ok, why = check_robot(robots.get(r) or {}, goal, r in carriers)
        checks[r] = {"ok": ok, "why": why}
    oks = [c["ok"] for c in checks.values()]
    status = "bad" if False in oks else "unread" if None in oks else "ok"
    return {"status": status, "checks": checks}


def _service_ask(node, node_name: str, deadline: float):
    """node_name/get_parameters에 묻는 함수(names -> 값 목록 · 답 없으면 None)와 까닭. 서비스가 마감까지 안 뜨면 (None, 까닭)."""
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    cli = node.create_client(GetParameters, f"{node_name}/get_parameters")
    while not cli.wait_for_service(timeout_sec=2.0):
        if time.monotonic() > deadline:
            return None, f"{node_name}/get_parameters not up"

    def ask(names):
        fut = cli.call_async(GetParameters.Request(names=names))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
        res = fut.result()
        return None if res is None else [parameter_value_to_python(v) for v in res.values]
    return ask, ""


def read_params(node, node_name: str, names: list[str], wait_s: float, ask=None,
                sleep=time.sleep, clock=time.monotonic):
    """names를 한 번에 읽는다. rclcpp 파라미터 서비스는 하나라도 선언 안 된 이름이 있으면 빈 답을 준다. Nav2는 플러그인
    파라미터와 트리 경로를 configure 때 선언하므로, 답이 모자라면 2 s마다 다시 묻다가 wait_s가 지나면 (None, 까닭)을 준다
    (12-14 마지막 H4 1 · 2판: 모자란 답을 그대로 읽어 KeyError로 죽음)."""
    deadline = clock() + wait_s
    if ask is None:
        ask, why = _service_ask(node, node_name, deadline)
        if ask is None:
            return None, f"{why} in {wait_s:.0f} s"
    while True:
        values = ask(names)
        if values is not None and len(values) == len(names):
            return dict(zip(names, values)), ""
        why = (f"{node_name}: no reply in 15 s" if values is None else
               f"{node_name}: {len(values)} of {len(names)} parameters answered (not declared) for {wait_s:.0f} s")
        if clock() > deadline:
            return None, why
        sleep(2.0)


def read_robot(node, robot: str, goal: str, wait_s: float, read=read_params) -> dict:
    """controller_plugins를 먼저 읽고, 그 목록에 goal이 있을 때만 goal 블록 값을 읽는다(청소 로봇에는 그 블록이 없어
    물으면 빈 답이 온다). 그다음 행동 트리 경로와 그 파일의 default_controller 값들."""
    cs = f"/{robot}/controller_server"
    got, why = read(node, cs, ["controller_plugins"], wait_s)
    if got is None:
        return {"why": why}
    rec = {"controller_plugins": got["controller_plugins"]}
    if goal in list(got["controller_plugins"] or []):
        g, why = read(node, cs, [f"{goal}.plugin", f"{goal}.vx_max"], wait_s)
        if g is None:
            return {**rec, "why": why}
        rec.update(goal_plugin=g[f"{goal}.plugin"], goal_vx_max=g[f"{goal}.vx_max"])
    got, why = read(node, f"/{robot}/bt_navigator", ["default_nav_to_pose_bt_xml"], wait_s)
    if got is None:
        return {**rec, "why": why}
    path = got["default_nav_to_pose_bt_xml"]
    rec["tree"] = path
    try:
        rec["tree_defaults"] = tree_defaults(Path(path).read_text(encoding="utf-8"))
    except (OSError, TypeError) as e:
        rec["why"] = f"cannot read tree {path}: {e}"
    return rec


def status(path: Path) -> str:
    try:
        d = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return "unread"
    return d.get("status") if d.get("status") in ("ok", "bad", "unread") else "unread"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path)
    ap.add_argument("--status", type=Path)
    ap.add_argument("--goal")
    ap.add_argument("--carriers", default="pode1,pode2")
    ap.add_argument("--cleaners", default="pode3")
    ap.add_argument("--wait-s", type=float, default=300.0)
    a = ap.parse_args(argv)
    if a.status:
        st = status(a.status)
        print(st)
        return {"ok": 0, "bad": 4}.get(st, 3)
    if a.out is None or not a.goal:
        ap.error("--out and --goal (or --status)")
    carriers = [r for r in a.carriers.split(",") if r]
    cleaners = [r for r in a.cleaners.split(",") if r]
    import rclpy
    rclpy.init()
    node = rclpy.create_node(f"fh4_ctl_probe_{os.getpid()}")
    t0 = time.time()
    try:
        robots = {r: read_robot(node, r, a.goal, a.wait_s) for r in carriers + cleaners}
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    rec = {"goal": a.goal, "carriers": carriers, "cleaners": cleaners, "robots": robots,
           **verdict(robots, a.goal, carriers, cleaners), "read_after_s": round(time.time() - t0, 1)}
    (a.out / "ctl_probe.json").write_text(json.dumps(rec, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(rec, ensure_ascii=False))
    return {"ok": 0, "bad": 4}.get(rec["status"], 3)


if __name__ == "__main__":
    sys.exit(main())
