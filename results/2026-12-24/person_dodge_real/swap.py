#!/usr/bin/env python3
"""팀 키트 스크립트를 고치지 않고 한 대용으로 바꾼 글을 낸다. 바꿀 줄이 정확히 하나가 아니면 멈춘다.

    python3 swap.py robots <robots.sh> pode1   |   python3 swap.py fleet <fleet.sh> pode1
"""
import sys

kind, path, name = sys.argv[1:]
text = open(path, encoding="utf-8").read()
SWAPS = {
    # 시작 자리와 스위치는 세 대일 때와 같고, 켜는 대상만 한 대다
    "robots": [('order=("$CLEANER")', f'order=("{name}")'),
               ('  for ns in "${NAMES[@]}"; do [ "$ns" = "$CLEANER" ] || order+=("$ns"); done\n', "")],
    "fleet": [("[[ $names =~ ^pode[0-9]+\\ pode[0-9]+(\\ pode[0-9]+)?$ ]] ||", f'[ "$names" = {name} ] ||'),
              ('[[ " $names " == *" $cleaner "* ]] ||', "true ||"),
              ('cleaners:="$cleaner"', "cleaners:=")],
}
for old, new in SWAPS[kind]:
    if text.count(old) != 1:
        sys.exit(f"{path}: 바꿀 줄이 {text.count(old)}개다(하나여야 한다): {old.strip()}")
    text = text.replace(old, new)
print(text)
