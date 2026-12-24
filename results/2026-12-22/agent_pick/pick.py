#!/usr/bin/env python3
"""고르는 판의 고장 넣기(README.md 3절). agent_gz/inject.py의 받기 · 넣기 · 기록을 그대로 쓰고 차례와 치우기만 다르다.
  pick.py <판 폴더> --plan "P1 P2 P3 P1 ..."
cases.yaml의 고장을 차례로 하나씩(when: planner가 적힌 후보는 계획기 구간에서만): Q2로 가는 운반 로봇이 후보 자리 REACH_M 안을 지나면 그 자세로 옮기고(바퀴 2 s 막음, AMCL에도 알림)
그때의 물체를 놓는다. 에이전트가 어느 로봇이든 맡고 있으면 넣지 않고 기다린다. 풀리거나, LIMIT_S가 지나거나, 관제가 격리하면 끝낸다.
못 풀었으면 사람 역할로 물체를 치우고 로봇을 빈 자리로 옮긴다. 격리됐으면 confirm_clear와 reinstate를 부른다(두 칸 같음).
hand 칸이 읽을 행동 목록(hand.json)도 고장마다 여기서 쓴다. 다른 칸에서는 아무도 읽지 않는다. 시각은 모두 시뮬 시각이다."""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "agent_gz"))
import faultlib as fl  # noqa: E402
import inject as base  # noqa: E402
from caselib import CASES, at_layout, near_pose  # noqa: E402
from holdwatch import HoldWatch  # noqa: E402

Q2 = fl.NODES["Q2"][:2]
REACH_M = 0.52  # 이만큼 안을 지나는 로봇만 옮긴다. 0.45면 남쪽 통로로 가는 로봇(P1 자리에서 0.46 ~ 0.51 m)이 들지 않았다(agent_gz README 7.3)
NEAR_M = 0.30  # 막힘은 넣은 자리 이만큼 안에서 선 것만 센다
ARM_S = 300.0  # 기회를 기다리는 상한
TELL_S = 2.5  # 새 자리를 알린 뒤 로봇이 그 자리를 보고하기를 기다리는 상한. AMCL은 map -> odom을 1 s 앞선 시각으로 내서 1.0 ~ 1.2 s 걸린다
STOP_S = 0.5  # 옮기기 전에 바퀴를 막고 기다리는 시간: 구르던 채로 옮기면 놓은 뒤 3 ~ 9 mm 더 나가 진열대에 닿는다(t2)
NO_EFFECT_S = 30.0  # 넣고 이 안에 서지 않으면 효과 없음
SAFE = [(0.30, 0.45, 0.0), (0.42, 0.56, 0.0), (1.13, 0.58, 0.0), (1.42, 0.58, 0.0), (0.30, 0.62, 0.0)]  # 사람이 로봇을 옮겨 놓는 빈 자리


def held_by(zones, robot):
    """robot이 쥔 구역. 여럿이 함께 쥔 구역의 holder는 "pode1,pode2"처럼 쉼표로 이어져 온다(fleet_core views.py)."""
    return sorted(z for z, who in zones if robot in who.split(","))


class Picker(base.Injector):
    def __init__(self, out, plan, robots, cleaner):
        super().__init__(out, "A", robots, cleaner)
        from fleet_interfaces.msg import ZoneStateArray
        from fleet_interfaces.srv import ConfirmClear, Reinstate
        self.srv = {"clear": ConfirmClear, "reinstate": Reinstate}
        self.cli = {"clear": self.create_client(ConfirmClear, "/fleet/confirm_clear"),
                    "reinstate": self.create_client(Reinstate, "/fleet/reinstate")}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.zones = []
        self.create_subscription(ZoneStateArray, "/fleet/zones", lambda m: setattr(self, "zones", [(z.zone_id, z.holder) for z in m.zones]), latched)
        self.cases = {k: at_layout(c, self.layout) for k, c in CASES.items()}
        self.queue = list(plan)
        self.agent = HoldWatch(out / "fleet_record.jsonl")
        self.count = {}
        self.isolated = {}  # 로봇 -> 격리 시각
        self.op = None  # 사람 역할이 지금 하는 일
        self.said = {}  # 로봇 -> 로봇이 관제에 보고한 자세
        self.legs = {r: [] for r in robots}  # 로봇 -> 지난 다리(SEGMENT_DONE)의 (시각, 끝 점)들
        self.hand({})
        self.log({"what": "plan", "plan": self.queue})

    def _event(self, m):
        super()._event(m)
        if m.code == "ROBOT_ISOLATED" and m.source in self.robots:
            self.isolated.setdefault(m.source, self.now())
        elif m.code == "SEGMENT_DONE" and m.source in self.legs:
            self.legs[m.source].append((self.now(), m.detail.rsplit(" ", 1)[-1]))

    def _state_sub(self, r):
        super()._state_sub(r)
        from fleet_interfaces.msg import RobotState
        self.create_subscription(RobotState, f"/{r}/state", lambda m: self.said.__setitem__(r, (m.pose.x, m.pose.y, m.pose.theta)),
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    def hand(self, actions):
        tmp = self.out / "hand.json.tmp"
        tmp.write_text(json.dumps(actions))
        os.replace(tmp, self.out / "hand.json")

    # ---- 넣기 ----
    def to_q2(self, r):
        pts = self.fresh_path(r)
        return bool(pts) and math.dist(pts[-1], Q2) <= 0.05 and self.moving(r)

    def try_case(self, f):
        case = self.cases[f["kind"]]
        if f.get("undo"):  # 되돌려 알린 참 자리를 로봇이 쓸 때까지 세워 둔다. 새 자리를 보고하기 전이면 옛 보고가 참 자리와 같으므로 보고로는 가를 수 없다: 시간을 다 기다린다
            if self.now() >= f["hold"][1]:
                f["hold"] = f["told"] = f["undo"] = None
                self.freeze("")
            return False
        held = self.agent.held()
        if held:  # 맡은 동안에 넣으면 그 접촉과 막힘이 앞의 복구와 섞인다(GA1b 171 s). 멈춰 세운 로봇도 놓아준다
            if f.get("hold"):
                self.let_go(f)
            if not f.get("waited"):
                f["waited"] = True
                self.log({"what": "waits_for_the_agent", "robots": sorted(held)})
            return False
        if f.get("hold"):
            r, until = f["hold"]
            if f.get("told"):  # 새 자리를 알렸다: 로봇이 그 자리를 보고하기 시작하면 그때 옮긴다
                there = near_pose(self.said.get(r), f["told"])
                if not there and self.now() < until:
                    return False
                if there and self.right_leg(case, r) and self.place(f, case, r):
                    f["hold"] = f["told"] = None
                    return True
                self.let_go(f)
                return False
            still = self.speed(r, 0.15) <= 0.01
            if self.now() < until or (not still and self.now() < until + 1.0):
                return False
            if not still or not self.right_leg(case, r) or not self.room(case, r):
                self.let_go(f)
                return False
            # 옮긴 다음에 알리면 관제와 로봇이 1 s 넘게 옛 자리를 믿는다: 그 사이의 막힘은 틀린 자리로 판단한다(12-24 점검 H1 Z-1)
            f["told"], f["hold"] = self.believed(case), (r, self.now() + TELL_S)
            self.initialpose(r, *f["told"], var_xy=1e-6, var_yaw=1e-6)  # 아직 옛 자리의 lidar로 어긋나지 않게 좁게 준다
            return False
        for r in self.carriers:
            p = self.pose(r)
            if not p or r in self.isolated or not self.to_q2(r) or not self.right_leg(case, r):
                continue
            x, y, yaw = p
            if "freeze_s" in case:
                if fl.aisle_of(x, y) is None or not 0.75 <= x <= 1.50:
                    continue
                self.freeze(r)
                f.update(target=r, thaw_at=self.now() + case["freeze_s"], spot=(x, y), detail={"at": [round(v, 3) for v in p]})
                self.hand({r: case["hand"]})
                return True
            if math.dist((x, y), case["pose"][:2]) <= REACH_M and self.room(case, r):
                self.freeze(r)
                f["hold"] = (r, self.now() + STOP_S)
                return False
        return False

    def let_go(self, f):
        """넣지 못하고 놓아준다. 새 자리를 이미 알렸으면 참 자리로 되돌려 알리고, 로봇이 그 자리를 쓰기까지의 시간(TELL_S)을 다 기다린 뒤에 놓아준다."""
        r = f["hold"][0]
        if f.get("told"):
            f["told"], f["hold"], f["undo"] = self.pose(r), (r, self.now() + TELL_S), True
            self.initialpose(r, *f["told"])
            self.log({"what": "gave_up_after_telling", "robot": r})
            return
        f["hold"] = None
        self.freeze("")

    @staticmethod
    def believed(case):
        """AMCL에 알리는 자리: 후보 자리에 믿는 자리의 어긋남을 더한 것."""
        (x, y, deg), (dx, dy, ddeg) = case["pose"], [*(case.get("believed") or (0.0, 0.0)), 0.0][:3]
        return x + dx, y + dy, math.radians(deg + ddeg)

    def right_leg(self, case, r):
        """when: planner인 후보는 로봇이 계획기로 길을 만드는 구간을 달릴 때만 넣는다: 주어진 길을 따르는 구간에서는 막힌 자리에서도 그 길로 나간다."""
        return case.get("when") != "planner" or self.agent.planning(r)

    def room(self, case, r):
        """후보 자리와 물체 자리가 비었으면 (로봇 자리, [(물체, 몸)]), 아니면 None."""
        dest = (case["pose"][0], case["pose"][1], math.radians(case["pose"][2]))
        others = {o: q for o, q in self.poses().items() if o != r}
        boxes = list(self.layout.values())
        if not fl.clear_of(fl.body_at(*dest), others, boxes=boxes, robot_m=0.15, static_m=0.001, box_m=0.005, fixed_m=None):
            return None
        shapes = [(o, fl.circle_poly(*o["at"]) if o["kind"] == "person" else fl.rect_at(o["at"][0], o["at"][1], fl.BOX[0], fl.BOX[1], math.radians(o["at"][2])))
                  for o in case.get("objects") or []]
        return (dest, shapes) if all(fl.clear_of(poly, {**others, r: dest}, boxes=boxes, robot_m=0.05, static_m=0.0) for _, poly in shapes) else None

    def place(self, f, case, r):
        """멈춘 로봇을 후보 자리로 옮기고 물체를 놓는다. 그사이 자리가 찼거나 격리됐으면 거짓(다시 기회를 기다린다)."""
        p, got = self.pose(r), self.room(case, r)
        if not p or not got or r in self.isolated:
            return False
        dest, shapes = got
        if not self.teleport(r, *dest):
            self.log({"what": "teleport_failed", "robot": r})
            return False
        f["dest"] = self.believed(case)  # reinit이 AMCL에 알리는 자리
        for _ in range(3):
            self.initialpose(r, *f["dest"])
            time.sleep(0.05)
        done = [o["name"] for o, _ in shapes if (self.spawn_person(o["name"], *o["at"]) if o["kind"] == "person" else
                                                 self.spawn_box(o["name"], *o["at"][:2], math.radians(o["at"][2]), fl.BOX[0], fl.BOX[1]))]
        now = self.now()
        f.update(target=r, objects=done, thaw_at=now + base.THAW_S, reinit=[now + 0.5, now + 1.0], spot=dest[:2],
                 detail={"from": [round(v, 3) for v in p], "to": [round(v, 3) for v in dest], "believed": [round(v, 3) for v in f["dest"]]})
        if len(done) < len(shapes):
            self.log({"what": "partial", "placed": done})
        if self.agent.held():  # 놓는 1초 남짓 사이에 에이전트가 다른 로봇을 맡았다: 막을 수 없어 적어 둔다
            self.log({"what": "agent_took_over_while_placing", "robots": sorted(self.agent.held())})
        self.hand({r: case["hand"]})
        return True

    # ---- 차례 ----
    def _tick(self):
        now = self.now()
        if now <= 0.0:
            return
        if self.t_start is None:
            self.t_start, self.wait_until = now, now + 5.0
        if self.op is not None:
            self.operate(now)
            return
        f = self.cur
        stray = next(iter(self.isolated), None)
        if stray and (f is None or f["phase"] == "armed" and not f.get("hold")):  # 고장 밖에서 격리된 로봇도 사람 역할이 되돌린다(고장 결과에는 넣지 않는다)
            self.log({"what": "stray_isolated", "robot": stray, "fault": "-"})
            self.op = {"robot": stray, "step": "clear", "at": now + 2.0, "tries": 0}
            return
        if f is None:
            if now >= self.wait_until and self.queue:
                kind = self.queue.pop(0)
                self.count[kind] = self.count.get(kind, 0) + 1
                self.cur = {"id": f"{kind}-{self.count[kind]}", "kind": kind, "phase": "armed", "armed_at": now}
                self.log({"what": "armed", "name": CASES[kind]["name"]})
            elif not self.queue and not getattr(self, "_ended", False):
                self._ended = True
                self.log({"what": "schedule_done"})
            return
        if f.get("thaw_at") is not None and now >= f["thaw_at"]:
            f["thaw_at"] = None
            self.freeze("")
        for t in list(f.get("reinit") or []):
            if now >= t:
                f["reinit"].remove(t)
                self.initialpose(f["target"], *f["dest"])
        if f["phase"] == "armed":
            if self.try_case(f):
                f.update(phase="injected", injected_at=now)
                self.log({"what": "injected", "target": f["target"], "objects": f.get("objects"), "detail": f["detail"]})
            elif now - f["armed_at"] > ARM_S and not f.get("hold"):
                self.finish(f, "not_injected")
            return
        r = f["target"]
        if f["phase"] == "injected":
            hit = fl.stuck_now(self.track[r], f["injected_at"], near=(*f["spot"], NEAR_M))
            if hit:
                f.update(phase="stuck", stuck_at=hit[0], stuck_xy=hit[1])
                self.log({"what": "stuck", "target": r, "at": round(hit[0], 3), "xy": [round(v, 3) for v in hit[1]], "state": self.state[r]})
            elif now - f["injected_at"] > NO_EFFECT_S:
                self.finish(f, "no_effect")
            return
        if f["phase"] == "stuck":
            got = fl.solved_at(self.track[r], self.goals[r], f["stuck_at"], f["stuck_xy"], now, self.legs[r])
            if got is not None and got - f["stuck_at"] <= fl.LIMIT_S:
                f.update(phase="solved", solved_at=got)
                self.log({"what": "solved", "target": r, "at": round(got, 3), "took_s": round(got - f["stuck_at"], 3)})
            elif r in self.isolated:  # 격리되면 사람이 풀 때까지 움직이지 않는다: 시간이 남았어도 못 푼 것이다
                self.finish(f, "fail", why="isolated")
            elif now - f["stuck_at"] > fl.LIMIT_S or got is not None:  # 상한을 넘겨 풀린 것도 못 푼 것이다
                self.finish(f, "fail", why="time")
            return
        if f["phase"] == "solved" and now - f["solved_at"] >= fl.CLEAR_AFTER_SOLVED_S:
            self.finish(f, "solved")

    def finish(self, f, how, why=""):
        now = self.now()
        if how != "solved":
            self.log({"what": how, "target": f.get("target"), "why": why})
        self.hand({})
        f["thaw_at"] = None
        self.freeze("")
        stay = [name for name in f.get("objects") or [] if not self.remove(name)]
        self.log({"what": "cleared", "outcome": how, "why": why})
        self.cur, self.wait_until = None, now + fl.SETTLE_S
        if stay:  # 남은 물체는 다음 고장의 결과를 바꾼다: 남은 차례를 그만둔다
            self.log({"what": "plan_stopped", "left": stay, "dropped": self.queue, "fault": "-"})
            self.queue = []
        r = f.get("target")
        if how == "fail" and r not in self.isolated:
            self.put_aside(r)
        elif r in self.isolated:
            self.op = {"robot": r, "step": "clear", "at": now + 1.0, "tries": 0}

    # ---- 사람 역할: 치우기 · 옮기기 · 다시 투입 ----
    def put_aside(self, r):
        others = {o: q for o, q in self.poses().items() if o != r}
        for spot in SAFE:
            if fl.clear_of(fl.body_at(*spot), others, boxes=list(self.layout.values()), robot_m=0.12, static_m=0.01, fixed_m=None) and self.teleport(r, *spot):
                for _ in range(3):
                    self.initialpose(r, *spot)
                    time.sleep(0.05)
                self.log({"what": "put_aside", "robot": r, "to": spot, "fault": "-"})
                return spot
        self.log({"what": "put_aside_failed", "robot": r, "fault": "-"})
        return None

    def operate(self, now):
        op = self.op
        r = op["robot"]
        if now < op["at"]:
            return
        if op["tries"] > 15:
            self.log({"what": "operator_gave_up", "robot": r, "step": op["step"], "fault": "-"})
            self.isolated.pop(r, None)
            self.op = None
            return
        if op["step"] == "clear":
            held = held_by(self.zones, r)
            if op.get("cleared") and not held:
                op.update(step="place", at=now)
                return
            self.call("clear", self.srv["clear"].Request(robot_id=r, zone_ids=held, note="pick run: removed by hand"))
        elif op["step"] == "place":
            op["spot"] = self.put_aside(r)
            op.update(step="again", at=now + 1.0) if op["spot"] else op.update(tries=op["tries"] + 1, at=now + 2.0)
        elif op["step"] == "again":
            self.initialpose(r, *op["spot"])
            op.update(step="reinstate", at=now + 2.0)
        elif op["step"] == "reinstate":
            self.call("reinstate", self.srv["reinstate"].Request(robot_id=r, basket="EMPTY", note="pick run: put back by hand"))

    def call(self, what, req):
        op = self.op
        op.update(at=math.inf, tries=op["tries"] + 1)

        def answered(fut):
            res = fut.result()
            self.log({"what": what, "robot": op["robot"], "accepted": res.accepted, "reason": res.reason, "detail": res.detail,
                      "zones": list(getattr(req, "zone_ids", [])), "fault": "-"})
            op["at"] = self.now() + 1.0
            if what == "clear":
                op["cleared"] = op.get("cleared") or res.accepted
            elif res.accepted:
                self.isolated.pop(op["robot"], None)
                self.op, self.wait_until = None, self.now() + fl.SETTLE_S
        self.cli[what].call_async(req).add_done_callback(answered)

    def close(self):
        if self.cur is not None and self.cur["phase"] != "armed":
            self.log({"what": "run_ended_during_fault", "phase": self.cur["phase"]})
        self.freeze("")
        self._flush()
        self.gz.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--plan", required=True)
    args = ap.parse_args()
    plan = args.plan.split()
    if not plan or set(plan) - set(CASES):
        sys.exit(f"unknown case in {plan}")
    rclpy.init()
    node = Picker(Path(args.out), plan, ["pode1", "pode2", "pode3"], "pode3")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
