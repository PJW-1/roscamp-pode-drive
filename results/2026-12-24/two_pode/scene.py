#!/usr/bin/env python3
"""두 대 장면의 진행(README.md 2절). agent_gz/inject.py의 받기 · 기록을 그대로 쓰고, 고장을 넣는 대신 장면을 연다.
  scene.py <판 폴더> <two.yaml|one.yaml>      run.sh가 관제가 뜬 뒤 띄운다
  scene.py --believed | --starts <장면 파일>   launch 인자 amcl_start_offset(믿는 자리의 어긋남) · start_at(시작 자세)의 글을 찍는다
  scene.py --scenario <장면 파일>              가짜 중앙 서버 · 팔이 읽을 시나리오를 찍는다(장면 줄을 빼고 시작 자리는 지도의 주차 칸 이름으로)
차례: 상자를 놓는다 → 막힌 로봇만 "바구니 비었음"으로 다시 투입한다(다른 로봇은 사람의 확인을 기다리며 서 있다) → 주문을 받은 막힌 로봇이
빠져나오거나, 격리되거나, LIMIT_S가 지날 때까지 본다. FILM=1이면 천장 카메라를 띄워 film.mp4로 녹화한다(film.py). 시각은 모두 시뮬 시각이다."""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
OLD = HERE.parents[1] / "2026-12-22"
sys.path[:0] = [str(OLD / "agent_gz")]

LIMIT_S = 180.0  # 다시 투입한 때부터. 넘으면 못 푼 것이다
OUT_X = (0.57, 1.66)  # 막힌 로봇의 중심이 이 밖이면 진열대 사이를 벗어난 것이다(진열대는 x 0.654 ~ 1.574, 몸은 앞 4.0 · 뒤 7.6 cm)
SETTLE_S = 3.0  # 상자를 놓고 costmap이 따라오기를 기다리는 시간
READY_S = 30.0  # 진행이 시작된 때부터 이만큼 지나야 투입한다: 관제가 막 떴을 때는 AI를 준비하는 데 13초까지 들어, 첫 물음이 시한을 넘긴다(README 7.2). 모든 칸에 같다
AFTER_S = 10.0  # 끝난 뒤 접촉을 더 보는 시간
ASK_S = 2.0  # 다시 투입을 거절당하면 이만큼 뒤에 다시
FREE_WITHIN_S = 90.0  # 이 안에 다시 투입하지 못하면 판을 끝낸다(무효)


def believed_arg(data: dict) -> str:
    return ";".join(f"{r}:{dx:g},{dy:g},{deg:g}" for r, (dx, dy, deg) in data["scene"]["believed"].items())


def starts_arg(data: dict) -> str:
    return ";".join(f"{r}:{x:g},{y:g},{deg:g}" for r, (x, y, deg) in ((r, c["start"]) for r, c in data["robots"].items()))


def scenario_of(data: dict) -> dict:
    """시나리오 읽기(fake_robots.scenario)는 모르는 키와 지도에 없는 시작 자리를 거절한다. 실제 시작 자리는 start_at이 정한다."""
    return {**{k: v for k, v in data.items() if k != "scene"}, "robots": {r: {"start": f"P-{i}"} for i, r in enumerate(data["robots"], 1)}}


def outcome(x: float, isolated: bool, waited: float) -> tuple[str, str]:
    """(solved | fail | '', 까닭). 벗어난 것을 먼저 본다."""
    if not OUT_X[0] < x < OUT_X[1]:
        return ("fail", "time") if waited > LIMIT_S else ("solved", "")
    if isolated:
        return "fail", "isolated"
    return ("fail", "time") if waited > LIMIT_S else ("", "")


def main():
    import faultlib as fl
    import inject as base
    import rclpy
    from fleet_interfaces.srv import Reinstate

    out, data = Path(sys.argv[1]), yaml.safe_load(Path(sys.argv[2]).read_text(encoding="utf-8"))
    scene, robots = data["scene"], list(data["robots"])

    class Scene(base.Injector):
        def __init__(self):
            super().__init__(out, "A", robots, None)
            self.queue, self.who, self.isolated = [], scene["stuck"], {}
            self.cli = self.create_client(Reinstate, "/fleet/reinstate")
            self.step, self.at, self.asked, self.film = "boxes", 0.0, 0, None
            (out / "hand.json").write_text(json.dumps({self.who: scene["hand"]}))

        def _event(self, m):
            super()._event(m)
            if m.code == "ROBOT_ISOLATED" and m.source in robots:
                self.isolated.setdefault(m.source, self.now())

        def _tick(self):
            now = self.now()
            if now <= 0.0 or now < self.at or len(self.poses()) < len(robots):
                return
            self.t_start = self.t_start if self.t_start is not None else now
            getattr(self, f"do_{self.step}")(now)

        def go(self, step, at):
            self.step, self.at = step, at

        def do_boxes(self, now):
            if self.film is None and os.environ.get("FILM") == "1":
                self.film = subprocess.Popen([sys.executable, str(HERE / "film.py"), str(out / "film.mp4")])
            for name, (x, y, deg) in scene["boxes"].items():
                if name not in self.objects and not self.spawn_box(name, x, y, math.radians(deg), fl.BOX[0], fl.BOX[1]):
                    self.go("boxes", now + 1.0)
                    return
            self.log({"what": "boxes", "names": sorted(self.objects)})
            self.go("free", max(now + SETTLE_S, self.t_start + READY_S))

        def do_free(self, now):
            """막힌 로봇만 다시 투입한다. 관제가 아직 바구니 확인 대기로 표시하지 않았으면 거절되므로 다시 부른다."""
            if now - self.t_start > FREE_WITHIN_S:
                self.log({"what": "not_freed"})
                self.go("done", now)
                return
            self.asked += 1
            self.go("free", math.inf)
            if not self.cli.service_is_ready():
                self.go("free", now + ASK_S)
                return
            req = Reinstate.Request(robot_id=self.who, basket="EMPTY", note="two-robot scene", request_id=f"{out.name}-{self.asked}")
            self.cli.call_async(req).add_done_callback(self.freed)

        def freed(self, fut):
            now, res = self.now(), fut.result()
            self.log({"what": "reinstate", "robot": self.who, "accepted": res.accepted, "reason": res.reason, "detail": res.detail})
            if not res.accepted:
                self.go("free", now + ASK_S)
                return
            self.t0 = now
            self.cur = {"id": "S-1", "kind": "S", "phase": "armed"}  # armed: 판이 끊겨도 inject.py의 치우기를 부르지 않는다
            self.log({"what": "injected", "target": self.who, "at": {r: [round(v, 4) for v in p] for r, p in self.poses().items()}})
            self.go("watch", now)

        def do_watch(self, now):
            how, why = outcome(self.pose(self.who)[0], self.who in self.isolated, now - self.t0)
            if how:
                self.log({"what": how, "target": self.who, "why": why, "took_s": round(now - self.t0, 2)})
                self.how = (how, why)
                self.go("after", now + AFTER_S)

        def do_after(self, now):
            self.log({"what": "cleared", "outcome": self.how[0], "why": self.how[1]})
            self.cur = None
            self.go("done", now)

        def do_done(self, now):
            if self.film is not None:
                self.film.terminate()  # 파일을 닫고 끝난다
                self.film.wait(timeout=20)
            self.log({"what": "schedule_done"})
            self._flush()
            self.go("nothing", math.inf)

    rclpy.init()
    node = Scene()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        if node.film is not None and node.film.poll() is None:
            node.film.terminate()


if __name__ == "__main__":
    if sys.argv[1].startswith("--"):
        loaded = yaml.safe_load(Path(sys.argv[2]).read_text(encoding="utf-8"))
        print({"--believed": believed_arg, "--starts": starts_arg,
               "--scenario": lambda d: yaml.safe_dump(scenario_of(d), sort_keys=False)}[sys.argv[1]](loaded))
    else:
        main()
