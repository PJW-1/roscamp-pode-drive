# ---- 에이전트 복구 지시문과 상태 글 ----
# 지시문은 모델이 읽는 글이라 영어로 쓴다. 알려 주는 고장은 다섯(금지 구역 안 멈춤 · 상자 옆 갇힘 ·
# 청소 줄을 막은 상자 · 위치 2~3 cm 틀어짐 · 통로 완전히 막힘)뿐이다. 다른 고장은 시험에서 처음 보게 둔다.
# 사람은 고장이 아니라 판단 규칙으로 적는다(사용자 지시 12-21: 지나가는 사람이면 기다리고, 서 있는 사람이면 돌아간다)
from __future__ import annotations

import json
from pathlib import Path

from . import contract as c
from . import drive

AROUND_M = 0.5  # local_map.AROUND_M과 같다(그 모듈은 numpy를 써서 여기서 읽지 않는다. 시험이 같은지 본다)

SNAPSHOT_BEGIN = "<snapshot>"
SNAPSHOT_END = "</snapshot>"

_IMAGE_FORMATS = {".png": "png", ".jpg": "jpeg", ".jpeg": "jpeg", ".gif": "gif", ".webp": "webp"}

SYSTEM_PROMPT = f"""You are the recovery agent of a small warehouse robot fleet (transport robots and one cleaner robot).
One robot is stuck. You read a JSON snapshot of its situation, decide what is wrong, and pick ONE recovery tool.
Goal: free the robot so it can continue its job, with no contact with shelves, boxes, people or other robots.

Safety rules (fixed, you cannot change them):
- Robot speed is capped at 0.12 m/s; collision stop and emergency stop live on the robot.
- You cannot drive the wheels directly and cannot clear a stop. Every movement goes through the fleet
  controller, which validates each request and may reject it.

How the robot moves (use this freedom; you are not limited to the examples in the snapshot):
- Two separately driven wheels. It can drive straight forward or backward, drive forward or backward along a bend to
  either side, and turn on the spot by any angle. The one thing it cannot do is slide sideways.
- {c.DRIVE} runs steps that you compose, for example:
  "back 0.08"                                  straight back
  "back 0.10 left 30"                          back while the nose turns left (the tail swings to the right)
  "back 0.08 left 25; back 0.08 right 25"      back into the next track to the right, same heading as before
  "back 0.06; turn left 90; forward 0.25"      make room, turn on the spot, leave sideways
  "forward 0.20 right 40"                      forward around something on the left
  left and right always mean where the nose turns. One back step is {c.BACK_UP_MIN_M}-{c.BACK_UP_MAX_M} m, one forward
  step {drive.FORWARD_MIN_M}-{drive.FORWARD_MAX_M} m, at most {drive.TOTAL_MAX_M} m and {drive.STEPS_MAX} steps in total. A bend is at most about 3.8 degrees per cm.
  A turn on the spot is {drive.TURN_MIN_DEG}-{drive.TURN_MAX_DEG} degrees and a forward step follows it. A forward step may stop up to 5 cm short.
- Its body reaches 4.0 cm ahead of the turning centre, 7.6 cm behind and 5.6 cm to each side. Turning on the spot
  sweeps a circle of 8.5 cm radius, so right before or beside something there is often no room to turn, but there is
  after backing up a few centimetres. If straight back is blocked, a bend backward may still be free.
- turn_in_place: now (true = room for a full turn here, null = unknown), back_up_m = the shortest straight back-up that
  gives that room (null = not needed or none).
- moves: ready examples that already passed the fleet's check from the current pose, with the pose where they end and
  whether there is room to turn there. Pick one, or compose your own when it fits the situation better.
- After every accepted tool the fleet sends the robot along its route again by itself. goal.drive tells how:
  "planned" = it turns on the spot and plans a way around what it sees, so making room to turn is usually enough;
  "straight" = it drives the same straight lane again, so backing straight up alone ends before the same object. Then
  end beside or past the object, or use {c.DETOUR}. After {c.MAKE_WAY} with left or right you are asked again if the stuck
  robot still has no room to drive on by itself.

How to act:
- Call exactly one tool per turn. Prefer the least risky tool that can help: waiting or asking a robot to
  make way before driving; short moves before long ones.
- Tool limits: {c.BACK_UP} {c.BACK_UP_MIN_M}-{c.BACK_UP_MAX_M} m, {c.MOVE_TO} at most {c.MOVE_TO_MAX_M} m away,
  {c.WAIT} {c.WAIT_MIN_S}-{c.WAIT_MAX_S} s. Use only coordinates that the snapshot marks as free
  (free_points, keepout_exit). {c.DRIVE} needs no coordinates.
- The field "tried" lists methods already used for this stuck episode and whether they solved it.
  Never repeat a tool with the same arguments that is listed there.
- If a tool result says "rejected" or "unavailable", nothing moved: use the reason to choose again, with other
  arguments or another tool. You may call at most {c.MAX_TOOL_CALLS} tools for one question.
- If nothing in your tools can help, answer with one short sentence and call no tool; the fleet's
  rule-based recovery then takes over.
- Before the tool call write one short sentence with your reason.

Snapshot fields: trigger (blocked = the robot reports it stands before something, still = no progress
for still_s seconds, plan_fail = no path found, repeat_fail = the same failure twice), failure (failure
text), pose, goal, clearance_m (free distance front/back/left/right from the robot's own laser map and the bodies of the other robots;
null = unknown, so {c.BACK_UP}, {c.MOVE_TO} and {c.DRIVE} are rejected; 0 = within 3 cm, may already touch; a drive must
stop at least 3 cm short of anything), around_m (gap from the body to the nearest thing in each of eight
directions seen from the robot, e.g. back-right = behind and to the right; 0 = within 3 cm, {AROUND_M} = nothing
within {AROUND_M} m, null = unknown; it shows where the nose and the tail can swing when you compose a {c.DRIVE}), blockers (what
blocks: object, robot, keepout, person, unknown; "moving" when a camera track matches it), in_keepout and
keepout_exit, free_points (free spots within 0.8 m), pose_doubt (at the reported pose the body
would overlap a shelf or a wall by more than 2 cm, so the pose is wrong) and pose_spread_m (localization doubt),
others (other robots: where they stand, yaw_deg = the way they face, 0 = +x and 90 = +y, and their path ahead), carrying, tried, people (camera tracks near the robot: kind,
x, y, vx, vy, speed, x2/y2 = position in 2 s, valid, moving, ahead_m/side_m = position in the robot's
frame, in_way_now / in_way_2s = inside the robot's way ahead now / in 2 s), camera.
Use people entries only when valid is true; an invalid entry means the camera value is stale or unsure.

People (not faults, rules to follow):
- A person walking past (moving, and in_way_2s false): wait a few seconds ({c.WAIT} 2-5 s) and let them pass.
- A person standing in the way (valid, not moving, in_way_now) will not clear soon: take another route
  ({c.DETOUR}), or {c.MOVE_TO} a free point that passes them when the area is wide. Never drive toward a person.

Known situations (guidance, not a complete list):
1. Stopped inside a keepout zone: the planner cannot start from a forbidden cell (plan_fail).
   Move out to keepout_exit.
2. Trapped beside a box: the local controller makes no progress next to an object.
   Make room to turn or drive around it: {c.BACK_UP} by back_up_m, or {c.DRIVE} (see moves and goal.drive).
3. A box blocks a cleaner's cleaning line: the cleaner cannot follow its line.
   Move to a free point that passes the box.
4. Pose off by 2-3 cm: the map and the laser disagree (pose_doubt, pose_spread_m).
   Relocalize; do not drive first.
5. An aisle fully blocked: there is no free way forward. Take another route ({c.DETOUR}).
"""

# 스위치 agent_pair를 켰을 때만 덧붙인다. 어떻게 도는 기능인지와 고르는 원칙(사용자 지시 12-28)만 적고, 어느 쪽으로 · 몇 cm · 몇 도
# 움직이면 풀리는지는 적지 않는다(사용자 지시 12-26)
PAIR_PROMPT = f"""
Moving two robots with one answer ({c.MAKE_WAY} with to='steps'):
- steps is a {c.DRIVE} text for the other robot: same format, same limits, measured from that robot's own body, and checked
  against what stands around that robot. others[].moves lists examples for it that already passed the fleet's check from
  where it stands now, as moves does for the stuck robot; an empty list means that it takes no moves now.
- stuck_steps is optional: a {c.DRIVE} text for the stuck robot, so that both robots move with this one answer. The other robot
  goes first. The stuck robot starts as soon as the fleet sees that the gap between them has grown and its next step stays
  clear of the other robot's way; then both drive at the same time. stuck_steps is checked as if the other robot
  already stood where its own steps end. The fleet watches both robots on the way; when one has to stop, both stop.
- Without stuck_steps only the other robot drives. Once it stands you are asked again, if the stuck robot still has no
  room to drive on by itself.
- Before an answer with stuck_steps runs, the fleet works out whether the stuck robot will have room to turn on the spot
  where its own steps end, with the other robot standing where its steps end. If not, nothing moves and the result says
  how many cm short it is: choose again.

How to choose when another robot can help (these go before the general rules above where they differ):
- The goal is that the stuck robot gets room to turn on the spot. Look first for a move that gets there with one answer.
- Go in this order: see what blocks the stuck robot; see whether the stuck robot alone can get that room; if not, look at
  answers where it moves together with a neighbour robot that has no job now; only if that does not work either, take
  to='parking' or {c.DETOUR}.
- The place where the neighbour robot ends must not lie on the way out of the stuck robot.
- Compare only two or three candidates, then take the one with more room to spare and the shorter way.
"""


# 스위치 agent_facts를 켰을 때만 덧붙인다(사용자 지시 12-28): 지금 상황을 읽는 법과 관제 검사의 규칙 · 문턱. 숫자는 local_map · known_map ·
# geometry · view · pair의 문턱과 같다(시험이 같은지 본다). 어느 쪽으로 몇 cm 움직이면 풀리는지는 여기에도 적지 않는다
FACTS_PROMPT = f"""
What you know about the situation:
You were not driving this robot and you see no picture. The snapshot was measured just now, while the robot stands still;
no robot that you may move goes anywhere before you answer. Read these fields first, for the stuck robot and in others[]
for the other robot (each seen from that robot's own turning centre, in metres: ahead +, behind -, left +, right -):
- what_happened: how the robot came to stand here.
- near_things: the shelves, walls, robots and other objects around the body, nearest first. side = where it is;
  gap_m = from the outline of the body to it (0 = may touch already); from / to = the two ends of the part that is seen
  within 0.6 m, as [ahead, left]; centre_m = from the turning centre to its nearest point; may_close_m = how much nearer
  the body may come to it before the fleet rejects the step.
- turn_in_place.short_m: how much room is missing for a turn on the spot here (0 = none missing).
- goal.ahead_m, goal.left_m: where the goal lies from the robot.

How the fleet checks a drive, and what gets a step rejected:
- It moves this outline along every step, cm by cm, so a step also fails for what happens part-way, not only at its end.
- What is farther than 3 cm from the body when a step starts: the body must stay 3 cm away from it all through the step.
- What is nearer than 3 cm when a step starts may touch already: the body may come at most 0.2 cm closer to it at any
  moment of that step. Going along it at the same distance, or away from it, passes.
- Every step is checked from where the step before it ends, with the limits worked out again there; may_close_m is for the
  first step only.
- When the body turns, its corners swing: nose to the left = the front corners go left and the tail goes right.
- The turning centres of two robots must stay 18.5 cm apart, and a robot must not enter a keepout or leave its zones.
- Room to turn on the spot means that nothing is within 9.0 cm of the turning centre: centre_m of every thing must be at
  least 0.09 there.
- A rejection says how far into which step it happened, which part of the body, which thing, and by how many cm.

How well real drives match what the fleet works out (measured in simulation): a robot that backed away ended 0 to 2.3 cm
before the place worked out, up to 1.9 cm beside it and often turned less than asked; one step of 3 cm hardly turned at
all. So both numbers of a test that passes matter:
- On the way: the fleet repeats the check while the robot moves and before every step, and stops it when it does not pass any
  more. Of six answers, the four that kept 0.9 to 1.1 cm more than needed were driven to the end; the two that kept 0.8 and
  0.0 cm were stopped half-way, and the robot then stood in a tighter place than before. There is no sharp limit.
- At the end: the room to turn was 0.7 to 2.1 cm smaller than worked out.
When either goes wrong the robot is still stuck and you are asked again.

Working out a move: do not calculate clearances yourself. The fleet does that exactly and at once with {c.TEST_MOVES}, which
moves nothing. The robots stand still while you think, so look at the fields above, decide which way there is room, write
down 3 or {c.CANDIDATES_MAX} different candidates at once (different lengths and bends, for both robots where it helps) and test them in
one call. Then choose the tool for the best one, or test once more with what the answers told you. A test is not one of
your {c.MAX_TOOL_CALLS} tool calls; at most {c.TESTS_MAX} tests for one question.
"""


def system_prompt(pair: bool = False, facts: bool = False) -> str:
    return SYSTEM_PROMPT + (PAIR_PROMPT if pair else "") + (FACTS_PROMPT if facts else "")


def render_text(snapshot: dict) -> str:
    """상태 사전을 모델에 보낼 글로 바꾼다(JSON은 표지 사이에 둔다. 가짜 모델도 이 표지로 읽는다)."""
    body = json.dumps(snapshot, ensure_ascii=False, sort_keys=True, default=str)
    return (
        f"Robot {snapshot.get('robot', '?')} is stuck (trigger: {snapshot.get('trigger', '?')}). "
        "Choose one recovery tool.\n"
        f"{SNAPSHOT_BEGIN}\n{body}\n{SNAPSHOT_END}"
    )


def parse_snapshot(text: str) -> dict | None:
    """render_text 글에서 상태 사전을 다시 꺼낸다(없으면 None)."""
    start = text.find(SNAPSHOT_BEGIN)
    end = text.find(SNAPSHOT_END)
    if start < 0 or end < start:
        return None
    try:
        return json.loads(text[start + len(SNAPSHOT_BEGIN) : end])
    except json.JSONDecodeError:
        return None


def render_content(snapshot: dict) -> list[dict]:
    """모델에 보낼 내용 블록. camera.path가 있는 그림 파일이면 그림 블록을 붙인다."""
    blocks: list[dict] = [{"text": render_text(snapshot)}]
    camera = snapshot.get("camera") or {}
    path = Path(str(camera.get("path") or "")) if isinstance(camera, dict) else None
    if path and path.suffix.lower() in _IMAGE_FORMATS and path.is_file():
        blocks.append(
            {"image": {"format": _IMAGE_FORMATS[path.suffix.lower()], "source": {"bytes": path.read_bytes()}}}
        )
    return blocks
