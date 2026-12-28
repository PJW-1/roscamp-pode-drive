# ---- 에이전트 복구(AGENT_RECOVERY)의 약속: 도구 · 결과 · 관제 쪽 실행 창구 · 이벤트 이름 ----
# 관제 틱(fleet_core), 도구 서버(mcp_tools.py), LLM 판단(advisor.py), 기억(memory.py)이 이 파일만 같이 본다.
# 움직임은 모두 관제를 거친다: 도구는 Gateway를 부르고, Gateway는 관제 틱 안에서 검사한 뒤 관제 명령을 낸다.
# 속도 상한 · 충돌 정지 · 비상 정지는 로봇 쪽에 있고 여기서 바꿀 길이 없다. confirm_clear와 cmd_vel 직접 발행은 도구가 아니다
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

# ---- 도구 여덟(사용자 지시 12-21: 서 있는 사람이면 돌아가는 판단을 할 수 있어야 한다 → 돌아가기를 더함.
# 12-23: 휘는 후진 · 물러나 돌아가기처럼 로봇을 자유롭게 움직일 수 있어야 한다 → 직접 짜는 움직임을 더함) ----
BACK_UP = "back_up"  # 온 길로 조금 물러나기
MOVE_TO = "move_to"  # 가까운 빈 점으로 가기
DRIVE = "drive"  # 짧은 움직임을 직접 짜기: 곧은 · 휘는 앞뒤 가기와 제자리 회전을 이어서(drive.py)
WAIT = "wait"  # 제자리에서 기다리기
MAKE_WAY = "make_way"  # 다른 로봇에게 비켜 달라고 하기: 주차 칸으로 보내거나, 그 자리에서 통로 한쪽에 붙어 서게(aside.py)
RELOCALIZE = "relocalize"  # 위치 다시 잡기
RL_ESCAPE = "rl_escape"  # RL 탈출 정책(정책이 없으면 "쓸 수 없음")
DETOUR = "detour"  # 이 길을 막힌 것으로 두고 다른 길로(관제 룰의 막힘 표시를 지금 쓴다)
TOOLS = (BACK_UP, MOVE_TO, DRIVE, WAIT, MAKE_WAY, RELOCALIZE, RL_ESCAPE, DETOUR)
# 도구마다 받는 인자 이름(Action.args · tried · 로봇과의 글이 이 이름을 쓴다)
TOOL_ARGS = {BACK_UP: ("distance_m",), MOVE_TO: ("x", "y"), DRIVE: ("steps",),
             WAIT: ("seconds",), MAKE_WAY: ("other_robot", "to"), RELOCALIZE: (), RL_ESCAPE: (), DETOUR: ()}
PARKING, LEFT, RIGHT = "parking", "left", "right"  # make_way의 to. left · right는 비켜 줄 로봇이 보는 방향에서
MAKE_WAY_TO = (PARKING, LEFT, RIGHT)
STEPS = "steps"  # to의 넷째 값(스위치 agent_pair): 그 로봇의 움직임을 직접 짠다. 단계 글은 steps, 막힌 로봇의 것은 stuck_steps에
OPTIONAL_ARGS = {MAKE_WAY: ("steps", "stuck_steps")}  # to=steps일 때만, 빈 글이 아닌 것만 인자로 센다
# 스위치 agent_facts를 켰을 때만 있는 도구: 후보 움직임을 움직이지 않고 계산만 해 본다. 고른 것이 아니므로 MAX_TOOL_CALLS에 세지 않는다
TEST_MOVES = "test_moves"
TESTS_MAX = 3  # 판단 하나에서 부를 수 있는 수
CANDIDATES_MAX = 4  # 한 번에 물을 수 있는 후보 수
MAX_TOOL_CALLS = 3  # 판단 하나에서 부를 수 있는 도구 수(거절 뒤 두 번 더. 사용자 지시 12-24: 두 번이면 거절 두 번으로 끝나 못 풀었다)

# ---- 도구 값의 범위(관제가 다시 검사한다. 넘으면 거절) ----
BACK_UP_MIN_M, BACK_UP_MAX_M = 0.03, 0.15  # pode_fsm backup_max_m 0.15와 같은 상한
MOVE_TO_MAX_M = 0.8  # 지금 자리에서 이 거리 안의 점만
WAIT_MIN_S, WAIT_MAX_S = 1.0, 15.0

# ---- 도구 결과 ----
ACCEPTED = "accepted"  # 관제가 받아 명령을 냈다
REJECTED = "rejected"  # 관제가 검사에서 거절했다(움직임 없음)
UNAVAILABLE = "unavailable"  # 이 도구를 지금 쓸 수 없다(예: RL 정책 없음)
RESULTS = (ACCEPTED, REJECTED, UNAVAILABLE)
UNKNOWN_NEAR = "that way is unknown (the robot's local costmap is missing, old or does not reach there)"


def extra_args(tool: str, args: dict) -> dict:
    """도구가 늘 받는 것 밖에, 이번에 쓰인 인자들."""
    return {n: args[n] for n in OPTIONAL_ARGS.get(tool, ()) if args.get(n)} if args.get("to") == STEPS else {}


# ---- 부르는 때 ----
STILL = "still"  # 목표가 열린 채 3 s 넘게 제자리
PLAN_FAIL = "plan_fail"  # 길 찾기 실패(로봇이 NAV_ABORTED로 goal을 끝냄)
REPEAT_FAIL = "repeat_fail"  # 같은 실패 두 번
BLOCKED_NOW = "blocked"  # 로봇이 BLOCKED를 보고함(바로. 사람 앞이면 person_wait_s 뒤)
TRIGGERS = (STILL, PLAN_FAIL, REPEAT_FAIL, BLOCKED_NOW)

# ---- 막은 것의 종류 ----
BLOCKER_KINDS = ("object", "robot", "keepout", "person", "unknown", "none")

# ---- 판단을 낸 곳 ----
FROM_LLM = "llm"  # 진짜 모델
FROM_FAKE = "fake"  # 키가 없어 가짜 응답
FROM_MEMORY = "memory"  # 두 판에서 성공한 방법을 LLM 없이 바로
FROM_RULE = "rule"  # 정해 둔 움직임에서 고르는 규칙(fixed_moves.py, agent_by_rule)

# ---- 넘김(룰 복구가 이어받는) 사유 ----
TIMEOUT = "timeout"  # 시한(기본 12 s) 안에 답 없음
ERROR = "error"  # 모델 · 도구 오류
BUDGET = "budget"  # 판의 호출 상한에 닿음
NO_ACTION = "no_action"  # 모델이 도구를 고르지 않음
TRIES = "tries"  # 시도 횟수를 다 씀
HANDOFFS = (TIMEOUT, ERROR, BUDGET, NO_ACTION, TRIES)

# ---- 관제 이벤트 코드(판정 · 표가 이 이름을 센다) ----
EV_TRIGGER = "AGENT_TRIGGER"  # 막힘을 보고 에이전트가 맡음
EV_DECISION = "AGENT_DECISION"  # 판단 하나(출처 · 도구 · 값 · 걸린 시간 · 호출 수)
EV_ACT = "AGENT_ACT"  # 도구 실행 결과(accepted / rejected / unavailable)
EV_REFUSED = "AGENT_REFUSED"  # 고른 도구를 관제가 거절함(도구 · 값 · 까닭)
EV_SOLVED = "AGENT_SOLVED"  # 풀림 확인(맡은 때부터 걸린 시간)
EV_RETRY = "AGENT_RETRY"  # 안 풀려 다른 방법으로 다시
EV_HANDOFF = "AGENT_HANDOFF"  # 룰 복구로 넘김(사유)
EV_RELEASED = "AGENT_RELEASED"  # 확인 끝에 정상 대기로 서 있어 맡기를 풂(풀림으로 세지 않음)
EV_POSE = "AGENT_POSE"  # 보고 자세가 지도와 안 맞음: 다시 찾아 고쳤거나, 못 찾았거나
EV_USAGE = "AGENT_USAGE"  # 판의 호출 수 · 토큰 · 비용 누계


@dataclass(frozen=True)
class Action:
    tool: str
    args: dict = field(default_factory=dict)


@dataclass(frozen=True)
class ActionResult:
    status: str  # RESULTS 중 하나
    detail: str = ""

    @property
    def ok(self) -> bool:
        return self.status == ACCEPTED


# ---- 관제 쪽 실행 창구. 구현은 관제 틱 안에서 검사하고 명령을 낸다(다른 스레드에서 불러도 된다) ----
class Gateway(Protocol):
    def back_up(self, robot: str, distance_m: float) -> ActionResult: ...

    def move_to(self, robot: str, x: float, y: float) -> ActionResult: ...

    def drive(self, robot: str, steps: str) -> ActionResult: ...

    def wait(self, robot: str, seconds: float) -> ActionResult: ...

    def make_way(self, robot: str, other: str, to: str, steps: str = "", stuck_steps: str = "") -> ActionResult: ...

    def relocalize(self, robot: str) -> ActionResult: ...

    def rl_escape(self, robot: str) -> ActionResult: ...

    def detour(self, robot: str) -> ActionResult: ...


# ---- 판단 하나의 결과 ----
@dataclass
class Decision:
    source: str  # FROM_LLM / FROM_FAKE / FROM_MEMORY
    action: Action | None = None  # 관제가 받은 동작(없으면 넘김)
    result: ActionResult | None = None
    handoff: str = ""  # HANDOFFS 중 하나(action이 없을 때)
    calls: int = 0  # 이 판단에 쓴 모델 요청 수
    input_tokens: int = 0
    output_tokens: int = 0
    cost_usd: float = 0.0
    latency_s: float = 0.0
    note: str = ""  # 모델이 남긴 짧은 까닭(기록용)
    talk: list = field(default_factory=list)  # 주고받은 글 · 부른 도구 · 들은 답의 차례(기록용. 관제에 닿지 못한 도구도 든다)
