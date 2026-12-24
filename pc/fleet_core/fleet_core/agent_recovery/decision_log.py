# ---- 에이전트 판단 기록(agent_log_path, 기본 끔): 판단마다 한 줄(JSON) ----
# 관제 사건(fleet_events)은 짧은 글이라 모델에 보낸 상태가 남지 않는다. 답이 시한을 넘기거나 도구가 거절됐을 때 까닭을 찾으려면
# 그때 보낸 상태 · 부른 도구 · 관제의 답이 모두 있어야 한다(12-24 판에서 남지 않았다). 읽는 쪽은 관제가 아니라 사람과 판정 도구다.
from __future__ import annotations

import json
from pathlib import Path


class DecisionLog:
    def __init__(self, path: str = ""):
        self._path = Path(path).expanduser() if path else None
        self.write_errors = 0

    def write(self, **row) -> None:
        """한 줄을 더한다. 못 써도 예외를 내지 않는다(기록 때문에 복구가 멈추면 안 된다)."""
        if self._path is None:
            return
        try:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            with self._path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
        except (OSError, ValueError, TypeError):
            self.write_errors += 1
