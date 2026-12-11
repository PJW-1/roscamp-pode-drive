#!/usr/bin/env python3
"""run_tuck.sh의 무효 판 까닭 셈(같은 실패 두 번이면 멈춤).

    python3 tuck_check.py reasons <check 끝 코드> <check 출력>   # 까닭 종류를 |로 이어 찍는다
    python3 tuck_check.py same <앞 까닭들> <이번 까닭들>          # 하나라도 겹치면 끝 코드 0, 아니면 1, 인자가 틀리면 2

- 까닭은 h4_judge.py --check가 찍는 JSON의 invalid 목록이고, 종류(rtf · memstop · fleet_record 없음)로 바꿔 센다.
  실시간 비 0.85와 None(없음)은 같은 rtf다(판 전 검토 뒤 고침). 모르는 까닭(접두사만 같은 것 포함)은 숫자만 #으로 바꾼 글이다.
- 검사 도구가 죽었거나 JSON이 아니거나, 무효라면서 까닭이 없으면 그것을 하나의 까닭(CHECK_FAILED)으로 센다.
- 앞 판과 까닭이 하나라도 겹치면 같은 실패다(판 전 검토 뒤 고침: 전에는 목록 전체가 같을 때만이었다).
"""
from __future__ import annotations

import json
import re
import sys

CHECK_FAILED = "check 실패"
SEP = "|"
# h4_judge.invalid가 내는 꼴 그대로(전체 일치)만 알려진 종류로 묶는다(판 전 검토 뒤 고침, 셋째: 전에는 접두사였다)
KINDS = ((r"real-time factor (None|-?\d+(\.\d+)?(e-?\d+)?) \(< \d+(\.\d+)? or missing\)", "rtf"),
         (r"MEMSTOP", "memstop"), (r"no fleet_record\.jsonl", "fleet_record 없음"))


def kind_of(why: str) -> str:
    for pattern, kind in KINDS:
        if re.fullmatch(pattern, why):
            return kind
    return re.sub(r"\d+(\.\d+)?", "#", why)


def reasons(stdout: str, rc: int) -> set[str]:
    try:
        why = json.loads(stdout.strip().splitlines()[-1])["invalid"]
    except (IndexError, ValueError, KeyError, TypeError):
        return {CHECK_FAILED}
    if not isinstance(why, list) or (rc != 0 and not why):
        return {CHECK_FAILED}
    return {kind_of(str(w)) for w in why}


def same_failure(prev: set[str], cur: set[str]) -> bool:
    return bool(prev & cur)


def split(text: str) -> set[str]:
    return {w for w in text.split(SEP) if w}


def main(argv) -> int:
    if argv[:1] == ["reasons"] and len(argv) == 3:
        print(SEP.join(sorted(reasons(argv[2], int(argv[1])))))
        return 0
    if argv[:1] == ["same"] and len(argv) == 3:
        return 0 if same_failure(split(argv[1]), split(argv[2])) else 1
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
