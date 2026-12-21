# ---- 에이전트 복구 지시문과 상태 글 ----
# 지시문은 모델이 읽는 글이라 영어로 쓴다. 알려 주는 고장은 다섯(금지 구역 안 멈춤 · 상자 옆 갇힘 ·
# 청소 줄을 막은 상자 · 위치 2~3 cm 틀어짐 · 통로 완전히 막힘)뿐이다. 다른 고장은 시험에서 처음 보게 둔다.
# 사람은 고장이 아니라 판단 규칙으로 적는다(사용자 지시 12-21: 지나가는 사람이면 기다리고, 서 있는 사람이면 돌아간다)
from __future__ import annotations

import json
from pathlib import Path

from . import contract as c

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

How to act:
- Call exactly one tool per turn. Prefer the least risky tool that can help: waiting or asking a robot to
  make way before driving; short moves before long ones.
- Tool limits: {c.BACK_UP} {c.BACK_UP_MIN_M}-{c.BACK_UP_MAX_M} m, {c.MOVE_TO} at most {c.MOVE_TO_MAX_M} m away,
  {c.WAIT} {c.WAIT_MIN_S}-{c.WAIT_MAX_S} s. Use only coordinates that the snapshot marks as free
  (free_points, keepout_exit).
- The field "tried" lists methods already used for this stuck episode and whether they solved it.
  Never repeat a tool with the same arguments that is listed there.
- If a tool result says "rejected" or "unavailable", you may choose a different tool once.
- If nothing in your tools can help, answer with one short sentence and call no tool; the fleet's
  rule-based recovery then takes over.
- Before the tool call write one short sentence with your reason.

Snapshot fields: trigger (blocked = the robot reports it stands before something, still = no progress
for still_s seconds, plan_fail = no path found, repeat_fail = the same failure twice), failure (failure
text), pose, goal, clearance_m (free distance front/back/left/right from the robot's own laser map;
null = unknown, so {c.BACK_UP} and {c.MOVE_TO} are rejected; 0 = within 3 cm, may already touch; a drive must
stop at least 3 cm short of anything), blockers (what
blocks: object, robot, keepout, person, unknown; "moving" when a camera track matches it), in_keepout and
keepout_exit, free_points (free spots within 0.8 m), pose_doubt and pose_spread_m (localization doubt),
others (other robots with their path ahead), carrying, tried, people (camera tracks near the robot: kind,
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
   Back up if the back is free, else move to a free point.
3. A box blocks a cleaner's cleaning line: the cleaner cannot follow its line.
   Move to a free point that passes the box.
4. Pose off by 2-3 cm: the map and the laser disagree (pose_doubt, pose_spread_m).
   Relocalize; do not drive first.
5. An aisle fully blocked: there is no free way forward. Take another route ({c.DETOUR}).
"""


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
