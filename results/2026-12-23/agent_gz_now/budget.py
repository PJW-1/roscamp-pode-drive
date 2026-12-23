#!/usr/bin/env python3
"""비용 상한. budget.py <판들의 뿌리> <관제 파라미터 원본 yaml> [상한 달러]
지금까지 쓴 돈을 모든 판(무효로 다시 돈 판도)의 AGENT_USAGE에서 더하고, 다음에 뜨는 판의 agent_call_cap(모델 요청 상한)을 남은 돈에 맞춘다.
요금이 안 적힌 물음(시한 넘김 · 오류)은 하나에 MISSED_USD로 넉넉히 센다. 남은 돈으로 요청 MIN_CALLS번을 못 하면 exit 8."""
import json
import os
import re
import sys
from pathlib import Path

CAP, MIN_CALLS = 20, 5
CALL_USD = 0.035  # 요청 하나에 잡는 돈. 지난 물음 101번의 요청 하나는 가장 비싼 것이 0.027달러였다
MISSED_USD = 0.05
FIELD = re.compile(r"\b(calls|cost_usd|timeouts|errors)=([0-9.]+)")


def spent(root):
    """판마다 관제가 누계로 적은 마지막 값의 합(판 폴더 하나가 관제 한 번이다)."""
    total = 0.0
    for path in sorted(Path(root).glob("*/fleet_record.jsonl")):
        last = None
        with open(path, encoding="utf-8") as f:
            for line in f:
                if '"AGENT_USAGE"' in line and line.endswith("\n"):
                    last = json.loads(line)["detail"]
        if last:
            got = {k: float(v) for k, v in FIELD.findall(last)}
            total += got["cost_usd"] + MISSED_USD * (got["timeouts"] + got["errors"])
    return total


def cap_for(left):
    return max(0, min(CAP, int(left / CALL_USD + 1e-9)))


def put_cap(params, cap):
    text = params.read_text(encoding="utf-8")
    new, n = re.subn(r"(?m)^agent_call_cap: \d+", f"agent_call_cap: {max(1, cap)}", text)
    assert n == 1, params
    if new != text:
        tmp = params.with_suffix(".tmp")
        tmp.write_text(new, encoding="utf-8")
        os.replace(tmp, params)


if __name__ == "__main__":
    limit = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    used = spent(sys.argv[1])
    calls = cap_for(limit - used)
    put_cap(Path(sys.argv[2]), calls)
    print(f"spent {used:.3f} of {limit:g} USD, the next run may ask {calls} times")
    sys.exit(0 if calls >= MIN_CALLS else 8)
