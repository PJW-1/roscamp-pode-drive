"""Gazebo 서비스 호출 도우미 프로세스. origin/exp/person-model-gz-2026-12-10의 tools/person_model_gz/gz_helper.py를
그대로 가져와 요청 타입 Pose(로봇 옮기기 set_pose)만 더했다.

gz.transport13 Node.request는 응답을 기다리는 동안 GIL을 놓지 않는다(12-10 실험: 1 s 동안 다른 스레드가 1번 돎).
판 노드 안에서 부르면 heartbeat 스레드와 받기가 함께 멈추고, 판 노드의 Python 구독 콜백과 서로 막혀
응답이 상한까지 오지 않을 때가 있다(12-10 다섯째 시도). 그래서 호출은 Python 구독이 없는 따로 된 프로세스가
하고, 판 노드는 파이프를 보면서 idle(spin)을 되풀이한다.
"""
from __future__ import annotations

import multiprocessing
import time

GIVE_UP_EXTRA_S = 3.0  # 도우미가 gz 상한을 넘겨 이만큼 더 답하지 않으면 새로 띄운다


def _types() -> dict:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.pose_v_pb2 import Pose_V
    return {"Boolean": Boolean, "EntityFactory": EntityFactory, "Entity": Entity, "Pose_V": Pose_V, "Pose": Pose}


def serve(conn):
    """(서비스, 요청 타입 이름, 요청 바이트, 응답 타입 이름, 상한 ms)를 받아 (ok, 응답 바이트)로 답한다.
    None을 받거나 파이프가 닫히면 끝낸다. 구독은 두지 않는다."""
    from gz.transport13 import Node
    types, node = _types(), Node()
    while True:
        try:
            job = conn.recv()
        except (EOFError, OSError):
            return
        if job is None:
            return
        service, req_name, data, rep_name, timeout_ms = job
        req = types[req_name]()
        req.ParseFromString(data)
        ok, rep = node.request(service, req, types[req_name], types[rep_name], timeout_ms)
        conn.send((bool(ok), rep.SerializeToString() if ok else b""))


class GzClient:
    """판 노드 쪽. request는 응답이 올 때까지 idle을 부르며 기다린다(파이프 대기는 GIL을 놓는다)."""

    def __init__(self, target=serve, args=()):
        self._target, self._args = target, tuple(args)
        self._start()

    def _start(self):
        ctx = multiprocessing.get_context("spawn")
        self._conn, child = ctx.Pipe()
        self._proc = ctx.Process(target=self._target, args=(child, *self._args), daemon=True)
        self._proc.start()
        child.close()

    @property
    def pid(self):
        return self._proc.pid

    def alive(self) -> bool:
        return self._proc.is_alive()

    def request(self, service, req, rep_type, timeout_ms, idle=lambda: time.sleep(0.01)):
        """(ok, 응답)을 돌려준다. 도우미가 죽었거나 상한 + GIVE_UP_EXTRA_S 안에 답하지 않으면 새로 띄우고 실패."""
        try:
            self._conn.send((service, type(req).__name__, req.SerializeToString(),
                             rep_type.__name__, int(timeout_ms)))
        except (OSError, EOFError):
            self._restart()
            return False, None
        give_up = time.monotonic() + timeout_ms / 1000.0 + GIVE_UP_EXTRA_S
        while not self._conn.poll():
            if time.monotonic() > give_up or not self._proc.is_alive():
                self._restart()
                return False, None
            idle()
        try:
            ok, data = self._conn.recv()
        except (OSError, EOFError):
            self._restart()
            return False, None
        rep = rep_type()
        if ok:
            rep.ParseFromString(data)
        return ok, rep

    def _restart(self):
        self.close()
        self._start()

    def close(self):
        try:
            self._conn.send(None)
        except (OSError, EOFError, ValueError):
            pass
        self._proc.join(1.0)
        if self._proc.is_alive():
            self._proc.kill()
            self._proc.join(1.0)
        self._conn.close()
