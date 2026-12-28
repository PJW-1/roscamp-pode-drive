# ---- 에이전트 복구 도구 여섯을 MCP 서버로 낸다 ----
# 도구는 막힌 로봇을 인자로 받지 않는다: 손잡이가 current_robot()으로 그 로봇만 Gateway에 넘긴다
# (모델이 다른 로봇을 움직일 길이 없다. make_way만 다른 로봇 이름을 받는다).
# 값 검사와 실행은 관제(Gateway)가 한다. Gateway가 예외를 내도 서버는 죽지 않고 "rejected: error ..."를 돌려준다
from __future__ import annotations

from collections.abc import Callable
from typing import Literal, NotRequired

from mcp.server.mcpserver import MCPServer
from typing_extensions import TypedDict

from . import contract as c

_VALIDATED = "The fleet controller validates every request and may reject it; a rejected request does not move the robot."


def _text(result: c.ActionResult, what: str) -> str:
    """ActionResult를 모델이 읽을 짧은 글로 바꾼다."""
    status = result.status if result.status in c.RESULTS else c.REJECTED
    return f"{status}: {what}" + (f" ({result.detail})" if result.detail else "")


def _call(what: str, fn: Callable[[], c.ActionResult]) -> str:
    """Gateway를 부르고 예외는 rejected 글로 바꾼다(서버를 살려 둔다)."""
    try:
        return _text(fn(), what)
    except Exception as exc:  # 어떤 예외든 모델에는 거절로 보인다
        return f"{c.REJECTED}: error {type(exc).__name__}: {exc}"[:300]


class Candidate(TypedDict):
    stuck_steps: NotRequired[str]
    other_robot: NotRequired[str]
    steps: NotRequired[str]


def build_server(gateway: c.Gateway, current_robot: Callable[[], str], pair: bool = False, facts: bool = False) -> MCPServer:
    """contract.TOOLS만 가진 MCP 서버를 만든다. pair면 make_way가 두 로봇의 단계도 받는다. facts면 후보를 계산만 해 보는 도구(TEST_MOVES)가
    더 있다(끄면 도구의 모양까지 전과 같다)."""
    server = MCPServer(name="pode-agent-recovery")

    @server.tool(
        name=c.BACK_UP,
        description=(
            "Back the stuck robot straight back along the way it came by distance_m metres "
            f"({c.BACK_UP_MIN_M}-{c.BACK_UP_MAX_M} m). Use when there is free space behind. " + _VALIDATED
        ),
    )
    def back_up(distance_m: float) -> str:
        return _call(f"back_up {distance_m} m", lambda: gateway.back_up(current_robot(), distance_m))

    @server.tool(
        name=c.MOVE_TO,
        description=(
            "Drive the stuck robot to a nearby free point (x, y) in map metres, at most "
            f"{c.MOVE_TO_MAX_M} m from its current pose (for example a keepout exit or a free point "
            "from the snapshot). The fleet plans the path. " + _VALIDATED
        ),
    )
    def move_to(x: float, y: float) -> str:
        return _call(f"move_to ({x}, {y})", lambda: gateway.move_to(current_robot(), x, y))

    @server.tool(
        name=c.DRIVE,
        description=(
            "Compose a short manoeuvre for the stuck robot yourself. steps is text, 1 to 4 steps separated by ';', run in "
            "order and measured from the robot's own body: 'back 0.08', 'forward 0.20', 'back 0.10 left 30' (backs up "
            "while the nose turns 30 degrees left, so the tail swings right), 'forward 0.25 right 40', "
            "'turn left 90; forward 0.25' (turns on the spot, then drives). " + _VALIDATED
        ),
    )
    def drive(steps: str) -> str:
        return _call(f"drive {steps}", lambda: gateway.drive(current_robot(), steps))

    @server.tool(
        name=c.WAIT,
        description=(
            f"Keep the stuck robot still for seconds ({c.WAIT_MIN_S}-{c.WAIT_MAX_S} s), for example "
            "until another robot or a person has passed. " + _VALIDATED
        ),
    )
    def wait(seconds: float) -> str:
        return _call(f"wait {seconds} s", lambda: gateway.wait(current_robot(), seconds))

    asks = (
        "Ask another robot (other_robot, its name in the snapshot) that has no job of its own right now to make way "
        "for the stuck robot. to='parking' sends it away to a parking place. to='left' or to='right' keeps it near "
        "where it is: it moves over and stands close along that side of the aisle, so that a robot can pass beside "
        "it. Left and right are as that other robot faces (its yaw_deg). The fleet picks the spot and the way "
        "there. ")

    if pair:
        @server.tool(
            name=c.MAKE_WAY,
            description=(
                asks + "to='steps' lets you compose its way yourself: steps is text for that robot in the format of "
                f"{c.DRIVE}, measured from its own body. With stuck_steps, the same kind of text for the stuck robot, both "
                "robots move with this one answer. steps and stuck_steps go only with to='steps'. " + _VALIDATED
            ),
        )
        def make_way_together(other_robot: str, to: Literal["parking", "left", "right", "steps"], steps: str = "", stuck_steps: str = "") -> str:
            texts = (steps, stuck_steps) if steps or stuck_steps else ()
            what = " ".join([f"make_way {other_robot} {to}", *(f"{name}='{text}'" for name, text in zip(("steps", "stuck_steps"), texts, strict=False) if text)])
            return _call(what, lambda: gateway.make_way(current_robot(), other_robot, to, *texts))
    else:
        @server.tool(name=c.MAKE_WAY, description=asks + _VALIDATED)
        def make_way(other_robot: str, to: Literal["parking", "left", "right"]) -> str:
            return _call(f"make_way {other_robot} {to}", lambda: gateway.make_way(current_robot(), other_robot, to))

    @server.tool(
        name=c.RELOCALIZE,
        description=(
            "Re-estimate the stuck robot's pose on the map (no driving). Use when the pose looks "
            "wrong, e.g. pose_doubt or a large pose_spread_m. " + _VALIDATED
        ),
    )
    def relocalize() -> str:
        return _call("relocalize", lambda: gateway.relocalize(current_robot()))

    @server.tool(
        name=c.RL_ESCAPE,
        description=(
            "Run the learned escape policy for a few seconds to wriggle out of a tight spot. "
            "Returns 'unavailable' when no policy is installed. " + _VALIDATED
        ),
    )
    def rl_escape() -> str:
        return _call("rl_escape", lambda: gateway.rl_escape(current_robot()))

    @server.tool(
        name=c.DETOUR,
        description=(
            "Give up this way: the fleet marks the blocked spot ahead and sends the stuck robot "
            "along another route (it may back out first). Use when the blocker will not clear soon, "
            "for example a person standing still in a narrow aisle or boxes across the aisle. " + _VALIDATED
        ),
    )
    def detour() -> str:
        return _call("detour", lambda: gateway.detour(current_robot()))

    if facts:
        @server.tool(
            name=c.TEST_MOVES,
            description=(
                f"Work out 1 to {c.CANDIDATES_MAX} candidate moves without moving anything. stuck_steps is the {c.DRIVE} text for the stuck "
                "robot; other_robot and steps are added when another robot moves too"
                + (f" (as in {c.MAKE_WAY} with to='steps')" if pair else "") + "; leave stuck_steps out to keep the stuck robot where it is. For each candidate the fleet says whether it "
                "passes the same checks as the real tools, else which step fails, where and by how much, and how many cm to spare "
                "the stuck robot would have for a turn on the spot at the end. It chooses nothing: afterwards call the tool "
                "that does the move you want."
            ),
        )
        def test_moves(candidates: list[Candidate]) -> str:
            try:
                return gateway.test_moves(current_robot(), [dict(one) for one in candidates])
            except Exception as exc:
                return f"error {type(exc).__name__}: {exc}"[:300]

    return server
