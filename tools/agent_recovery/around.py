"""몸 둘레 여덟 방향의 틈(around_m): 판단 시험(llm_judge.py --around)에서만 상태 글과 지시문에 더한다.

12-23 셋째 시험(코드 a4359c4db)에 있다가 제품에서 뺀 것과 글자까지 같다. 실제 관제는 이 값을 보내지 않는다."""
import math

import numpy as np
from fleet_core.agent_recovery import contract as c
from fleet_core.agent_recovery import prompts
from fleet_core.agent_recovery.geometry import DIRS
from fleet_core.agent_recovery.local_map import BODY, BODY_REACH_M, TOUCH_M, TURN_RING, _signed_gap

AROUND_M = 0.5  # 이 거리까지만 잰다
_AFTER = "stop at least 3 cm short of anything)"
_TEXT = f""", around_m (gap from the body to the nearest thing in each of eight
directions seen from the robot, e.g. back-right = behind and to the right; 0 = within 3 cm, {AROUND_M} = nothing
within {AROUND_M} m, null = unknown; it shows where the nose and the tail can swing when you compose a {c.DRIVE})"""


def around(near) -> dict | None:
    """방향은 회전 중심에서 본다(45도씩). 3 cm 안이면 0, 지도 창 밖이면 None."""
    if near is None:
        return None
    if not near._covers(TURN_RING * (1.0 + AROUND_M / BODY_REACH_M)):
        return dict.fromkeys(DIRS)
    out = np.full(len(DIRS), AROUND_M)
    if len(near.cells):
        sector = np.round(np.arctan2(near.cells[:, 1], near.cells[:, 0]) / (math.pi / 4)).astype(int) % len(DIRS)
        np.minimum.at(out, sector, _signed_gap(near.cells, BODY) - near._cell_m)
    return {name: 0.0 if gap <= TOUCH_M else math.floor(gap * 1000) / 1000
            for name, gap in zip(DIRS, out.tolist(), strict=True)}


def explain() -> None:
    """이 프로세스의 지시문에 around_m 설명을 더한다(한 번만)."""
    if _TEXT not in prompts.SYSTEM_PROMPT:
        assert prompts.SYSTEM_PROMPT.count(_AFTER) == 1
        prompts.SYSTEM_PROMPT = prompts.SYSTEM_PROMPT.replace(_AFTER, _AFTER + _TEXT)
