# ---- 서비스 호출 통신 로그: 줄 만들기 (설계안 3-2 ~ 3-4) ----
# 표준 라이브러리만 쓴다(rclpy · fleet_interfaces 없음). ts는 벽시계, ms는 monotonic 차이.
from __future__ import annotations

import os
import socket
import threading
import time
import uuid
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Callable

V = 1
DEFAULT_DIR = "~/iponic_logs/comm"
QUEUE_MAX = 10_000
REASON_MAX = 200
LOST_MIN_S = 120.0
SWEEP_S = 10.0
WARN_EVERY_S = 60.0
# 답을 못 받은 호출의 셈을 이 개수까지만 들고 있는다(오래된 키부터 지움)
ATTEMPTS_MAX = 10_000


@dataclass
class _Pending:
    key: tuple          # (name, target, ref)
    wall: float
    mono: float
    up_s: float
    mode: str
    attempt: int
    limit_ms: int


def _iso(wall: float) -> str:
    return datetime.fromtimestamp(wall, timezone.utc).isoformat(timespec="milliseconds")


class CommLog:
    def __init__(self, node, mode: Callable[[], str], boot_id: str | None = None, *,
                 wall: Callable[[], float] = time.time,
                 mono: Callable[[], float] = time.monotonic,
                 sink=None, thread: bool = True) -> None:
        self._node = node
        self._mode = mode
        self._wall = wall
        self._mono = mono
        self._sink = sink
        self._thread = thread
        self._lock = threading.Lock()
        self._open: dict = {}
        self._attempts: dict[tuple, int] = {}
        self._ready: dict[tuple, bool] = {}
        self._seq = 0
        self.dropped_lines = 0
        self.path: str | None = None
        self._host = socket.gethostname()
        self._node_name = node.get_name()
        self.boot_id = boot_id or uuid.uuid4().hex[:12]
        self._start_mono = mono()
        # 파라미터는 한 번만 읽는다. 이미 선언돼 있으면 다시 선언하지 않는다
        # (DEFAULT_DIR은 시험이 바꿀 수 있어 부를 때 읽는다)
        if not node.has_parameter("comm_log"):
            node.declare_parameter("comm_log", True)
        if not node.has_parameter("comm_log_dir"):
            node.declare_parameter("comm_log_dir", DEFAULT_DIR)
        self.enabled = bool(node.get_parameter("comm_log").value)
        self.dir = os.path.expanduser(str(node.get_parameter("comm_log_dir").value))
        if not self.enabled:
            node.get_logger().warning("comm log off (comm_log=false)")
            return
        with self._lock:
            self._emit({
                "v": V, "seq": 0, "kind": "header", "host": self._host,
                "node": self._node_name, "boot_id": self.boot_id,
                "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", ""),
                "discovery_server": os.environ.get("ROS_DISCOVERY_SERVER", ""),
                "ts": _iso(wall()),
            })

    # ---- 줄 내보내기 (Task 2: 여기에 쓰기 대기열이 들어온다) ----
    def _emit(self, line: dict) -> None:
        if self._sink is not None:
            self._sink.append(line)

    def _line(self, p: _Pending, phase: str, result: str, reason: str, ms) -> dict:
        self._seq += 1
        name, target, ref = p.key
        return {
            "v": V, "ts": _iso(p.wall), "seq": self._seq, "host": self._host,
            "node": self._node_name, "boot_id": self.boot_id, "up_s": p.up_s,
            "system_mode": p.mode, "kind": "srv", "side": "client", "name": name,
            "target": target, "ref": ref, "attempt": p.attempt, "phase": phase,
            "result": result, "reason": (reason or "")[:REASON_MAX], "ms": ms,
            "limit_ms": p.limit_ms,
        }

    def _mode_now(self) -> str:
        try:
            return str(self._mode())
        except Exception:
            return "UNKNOWN"

    # ---- 부르는 쪽 ----
    def sent(self, future, name: str, target: str = "", ref: str = "", limit_ms: int = 0) -> None:
        if not self.enabled:
            return
        key = (name, target, ref)
        with self._lock:
            n = self._attempts.pop(key, 0) + 1
            self._attempts[key] = n      # 넣은 순서를 새로 해 오래된 키가 앞에 오게 함
            while len(self._attempts) > ATTEMPTS_MAX:
                del self._attempts[next(iter(self._attempts))]
            now_mono = self._mono()
            self._open[future] = _Pending(key, self._wall(), now_mono,
                                          round(now_mono - self._start_mono, 3),
                                          self._mode_now(), n, limit_ms)
        future.add_done_callback(self._on_done)

    def _on_done(self, future) -> None:
        with self._lock:
            p = self._open.pop(future, None)
            if p is None:
                return
            ms = round((self._mono() - p.mono) * 1000.0, 3)
            try:
                res = future.result()
            except Exception as exc:
                self._emit(self._line(p, "answer", "ERROR", f"{type(exc).__name__}: {exc}", ms))
                return
            accepted = getattr(res, "accepted", True)
            result = "OK" if accepted else "REJECTED"
            self._attempts.pop(p.key, None)
            self._emit(self._line(p, "answer", result, getattr(res, "reason", "") or "", ms))

    def dropped(self, future, result: str) -> None:
        if not self.enabled:
            return
        with self._lock:
            p = self._open.pop(future, None)
            if p is None:
                return
            ms = round((self._mono() - p.mono) * 1000.0, 3)
            self._emit(self._line(p, "drop", result, "", ms))

    def ready(self, client, name: str, target: str = "") -> bool:
        ok = bool(client.service_is_ready())
        if not self.enabled:
            return ok
        key = (name, target)
        with self._lock:
            before = self._ready.get(key)
            self._ready[key] = ok
            if not ok and before is not False:
                p = _Pending((name, target, ""), self._wall(), self._mono(),
                             round(self._mono() - self._start_mono, 3),
                             self._mode_now(), None, 0)
                self._emit(self._line(p, "ready", "NOT_READY", "", None))
        return ok

    def sweep(self) -> int:
        """버린다는 알림 없이 오래 열린 줄을 LOST로 닫는다. 쓴 줄 수를 돌려준다."""
        if not self.enabled:
            return 0
        n = 0
        with self._lock:
            now = self._mono()
            for fut, p in list(self._open.items()):
                if now - p.mono >= max(p.limit_ms / 1000.0 * 10.0, LOST_MIN_S):
                    del self._open[fut]
                    self._emit(self._line(p, "drop", "LOST", "", None))
                    n += 1
        return n

    def close(self) -> None:
        pass


class _NullCommLog:
    enabled = False
    boot_id = ""
    path = None
    dropped_lines = 0

    def sent(self, future, name, target="", ref="", limit_ms=0) -> None:
        pass

    def dropped(self, future, result) -> None:
        pass

    def ready(self, client, name, target="") -> bool:
        return client.service_is_ready()

    def sweep(self) -> int:
        return 0

    def close(self) -> None:
        pass


NULL_COMM_LOG = _NullCommLog()
