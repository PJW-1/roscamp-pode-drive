# ---- 에이전트 복구의 기억: 상황 · 행동 · 결과를 쌓고, 서로 다른 판에서 두 번 성공한 방법을 LLM 없이 바로 쓴다 ----
# 규칙:
#   - 같은 상황에서 같은 방법이 서로 다른 판(run_id)에서 두 번 성공하면 "믿는 방법"이 된다. 다음부터 LLM 없이 바로 쓴다.
#   - 믿는 방법을 바로 썼다가 실패하면 믿음을 거둔다. 그 상황은 다시 LLM에 묻고, 거둔 뒤의 성공만 다시 센다.
# 상황은 위치 · 막은 것 · 부른 때로 거칠게 묶는다(같은 고장이 판마다 몇 cm씩 달라도 같은 상황이 되게).
# move_to의 점은 로봇 몸 기준(앞 +x, 왼쪽 +y) 어긋남으로 적어, 다른 자리 같은 상황에도 쓸 수 있게 한다.
from __future__ import annotations

import json
import math
import threading
from dataclasses import asdict, dataclass
from pathlib import Path

from .contract import (
    BACK_UP,
    DRIVE,
    MAKE_WAY,
    MOVE_TO,
    OPTIONAL_ARGS,
    PARKING,
    WAIT,
    Action,
    extra_args,
)

TRUST_RUNS = 2  # 서로 다른 판에서 이만큼 성공하면 믿는다
GRID_M = 0.05  # move_to 어긋남을 이 칸으로 반올림
SOLVED, FAILED = "solved", "failed"


@dataclass(frozen=True)
class Situation:
    role: str  # transport | cleaner
    trigger: str  # contract.TRIGGERS
    blocker: str  # 맨 앞 막은 것의 종류(contract.BLOCKER_KINDS)
    zone: str  # 지금 선 구역(없으면 "")
    in_keepout: bool
    carrying: bool

    def key(self) -> str:
        return "|".join((self.role, self.trigger, self.blocker, self.zone,
                         "keepout" if self.in_keepout else "-", "load" if self.carrying else "-"))


def situation_of(snapshot: dict, zone: str = "") -> Situation:
    blockers = snapshot.get("blockers") or []
    kind = blockers[0].get("kind", "unknown") if blockers else "none"
    if "moving" in (blockers[0] if blockers else {}):
        kind += ":moving" if blockers[0]["moving"] else ":standing"  # 지나가는 사람과 서 있는 사람은 다른 상황
    return Situation(snapshot.get("role", "transport"), snapshot.get("trigger", ""), kind, zone,
                     bool(snapshot.get("in_keepout")), bool(snapshot.get("carrying")))


# ---- 행동을 상황에 매이지 않는 꼴로(되돌릴 때는 지금 자세로 다시 푼다) ----
def method_of(action: Action, pose: tuple) -> str:
    args = action.args
    if action.tool == BACK_UP:
        return f"{BACK_UP}:{round(float(args.get('distance_m', 0.0)), 2):.2f}"
    if action.tool == DRIVE:
        return f"{DRIVE}:{args['steps']}"  # 단계는 처음부터 몸 기준이다
    if action.tool == MOVE_TO:
        x, y, yaw = pose
        dx, dy = float(args["x"]) - x, float(args["y"]) - y
        fx = dx * math.cos(yaw) + dy * math.sin(yaw)
        fy = -dx * math.sin(yaw) + dy * math.cos(yaw)
        return f"{MOVE_TO}:{_grid(fx):.2f}:{_grid(fy):.2f}"
    if action.tool == WAIT:
        return f"{WAIT}:{round(float(args.get('seconds', 0.0)))}"
    if action.tool == MAKE_WAY:
        to = args.get("to", PARKING)
        return ":".join((MAKE_WAY, *((to,) if to != PARKING else ()), *extra_args(MAKE_WAY, args).values()))  # 비켜 줄 로봇은 그때그때 다르다
    return action.tool


def action_of(method: str, pose: tuple, snapshot: dict) -> Action | None:
    tool, *rest = method.split(":")
    if tool == BACK_UP:
        return Action(BACK_UP, {"distance_m": float(rest[0])})
    if tool == DRIVE:
        return Action(DRIVE, {"steps": rest[0]})
    if tool == MOVE_TO:
        fx, fy = float(rest[0]), float(rest[1])
        x, y, yaw = pose
        return Action(MOVE_TO, {"x": round(x + fx * math.cos(yaw) - fy * math.sin(yaw), 3),
                                "y": round(y + fx * math.sin(yaw) + fy * math.cos(yaw), 3)})
    if tool == WAIT:
        return Action(WAIT, {"seconds": float(rest[0])})
    if tool == MAKE_WAY:
        robots = [b.get("robot") for b in snapshot.get("blockers") or () if b.get("robot")]
        steps = dict(zip(OPTIONAL_ARGS[MAKE_WAY], rest[1:], strict=False))
        return Action(MAKE_WAY, {"other_robot": robots[0], "to": rest[0] if rest else PARKING, **steps}) if robots else None
    return Action(tool, {})


def _grid(v: float) -> float:
    return round(round(v / GRID_M) * GRID_M, 2)


@dataclass(frozen=True)
class Record:
    run_id: str
    robot: str
    situation: str
    method: str
    outcome: str  # SOLVED | FAILED
    source: str  # contract.FROM_*
    t: float
    seconds: float = 0.0  # 맡은 때부터 풀릴 때까지(성공일 때)


# ---- 쌓인 기록과 믿는 방법 ----
class Memory:
    def __init__(self, path: str | Path | None = None):
        self._path = Path(path).expanduser() if path else None
        self._lock = threading.Lock()
        self.records: list[Record] = []
        self.broken = 0  # 읽지 못하고 건너뛴 줄(잘린 파일 등)
        self.write_errors = 0  # 파일에 쓰지 못한 기록(판 안에서는 기억한다)
        self._cut = False  # 파일이 줄 끝 없이 끝남(쓰다가 끊김): 다음 기록은 새 줄에서 시작한다
        try:
            data = self._path.read_bytes() if self._path is not None and self._path.exists() else b""
        except OSError:
            data, self.broken = b"", 1
        self._cut = bool(data) and not data.endswith(b"\n")
        for line in data.split(b"\n"):  # 줄마다 따로 푼다: 바이트가 깨진 줄 하나 때문에 나머지를 버리지 않는다
            if not line.strip():
                continue
            try:
                self.records.append(Record(**json.loads(line.decode("utf-8"))))
            except (ValueError, TypeError):  # UnicodeDecodeError도 ValueError다
                self.broken += 1

    def add(self, record: Record) -> None:
        """기록을 더한다. 파일에 못 써도 예외를 내지 않는다(기억 때문에 룰 복구로 넘기기가 막히면 안 된다)."""
        with self._lock:
            self.records.append(record)
            if self._path is not None:
                try:
                    self._path.parent.mkdir(parents=True, exist_ok=True)
                    with self._path.open("a", encoding="utf-8") as f:
                        f.write(("\n" if self._cut else "") + json.dumps(asdict(record), ensure_ascii=False) + "\n")
                    self._cut = False
                except OSError:
                    self.write_errors += 1

    def trusted(self, situation: str, skip=()) -> str | None:
        """그 상황의 믿는 방법. 여럿이면 가장 최근에 성공한 것. skip에 든 방법은 뺀다."""
        with self._lock:
            records = [r for r in self.records if r.situation == situation]
        # 기록은 쌓인 순서대로다(판마다 시계가 0부터라 t로는 앞뒤를 가리지 않는다)
        best, best_at = None, -1
        for method in sorted({r.method for r in records} - set(skip)):
            mine = [(i, r) for i, r in enumerate(records) if r.method == method]
            # 바로 썼다가 실패한 기록이 있으면 그 뒤의 성공만 센다
            cut = max((i for i, r in mine if r.outcome == FAILED and r.source == "memory"), default=-1)
            wins = [(i, r) for i, r in mine if i > cut and r.outcome == SOLVED]
            if len({r.run_id for _, r in wins}) >= TRUST_RUNS and wins[-1][0] > best_at:
                best, best_at = method, wins[-1][0]
        return best

    def summary(self) -> dict:
        with self._lock:
            records = list(self.records)
        return {"records": len(records), "solved": sum(r.outcome == SOLVED for r in records),
                "situations": len({r.situation for r in records})}
