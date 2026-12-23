#!/usr/bin/env python3
"""비용 상한. budget.py <판들의 뿌리> <관제 파라미터 원본 yaml> [상한 달러]
지금까지 쓴 돈을 모든 판(무효로 다시 돈 판도)의 AGENT_USAGE에서 더하고, 다음에 뜨는 판의 agent_call_cap(모델 요청 상한)을 남은 돈에 맞춘다.
요금이 안 적힌 물음(시한 넘김 · 오류)은 하나에 MISSED_USD로 센다. 뒤처리까지 끝나지 않은 판(도는 중이거나 끊긴 판)에는 적기 전의 물음 둘을 더한다.
exit 0 = 더 물어도 됨, 8 = 남은 돈으로 MIN_CALLS번을 못 물음(새 판을 시작하지 않는다. 상한은 0으로 적어 다시 도는 판도 묻지 못한다), 9 = 다 씀(주문이 아직 안 끝난 판은 멈춘다)."""
import json
import os
import re
import sys
from pathlib import Path

CAP, MIN_CALLS = 20, 5
CALL_USD = 0.035  # 판의 요청 상한을 정할 때 요청 하나에 잡는 돈. 지난 물음 101번의 요청 하나는 가장 비싼 것이 0.027달러였다
MISSED_USD = 0.05  # 요청 하나가 낼 수 있는 가장 큰 돈: 답 1024토큰(max_tokens) 0.02 + 글 7,500토큰 0.03
FIELD = re.compile(r"\b(calls|cost_usd|timeouts|errors)=([0-9.]+)")


def going(root):
    """맨 나중에 뜬 판의 주문이 아직 안 끝났나(앞서 끊긴 판은 보지 않는다). run.sh는 끝나면 meta.txt에 end를 적고 나서 치우고 판정한다."""
    metas = sorted(Path(root).glob("*/meta.txt"), key=lambda p: p.stat().st_ctime)
    return bool(metas) and "end: " not in metas[-1].read_text(encoding="utf-8")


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
        if not path.with_name("pick_judge.txt").exists():
            total += 2 * MISSED_USD
    return total


def cap_for(left):
    calls = min(CAP, int(left / CALL_USD + 1e-9))
    return calls if calls >= MIN_CALLS else 0


def put_cap(params, cap):
    text = params.read_text(encoding="utf-8")
    new, n = re.subn(r"(?m)^agent_call_cap: \d+", f"agent_call_cap: {cap}", text)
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
    sys.exit(9 if used >= limit and going(sys.argv[1]) else 0 if calls else 8)
