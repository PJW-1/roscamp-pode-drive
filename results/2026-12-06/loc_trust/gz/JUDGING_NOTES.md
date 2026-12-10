# G11 판정 때 주 세션이 손으로 볼 것 (판정 도구 고침-검토 3회 뒤 남은 지적, 12-06)

판정 도구 `g11_judge.py`는 고침-검토 3회를 채워 더 고치지 않는다. Codex 3회차(`e720983a` 범위)의 지적 둘은 판정 기준을 바꾸지 않고, 판정할 때 아래처럼 손으로 확인해 메운다. 확인 결과는 결과 README에 적는다.

1. 버림 판정: 도구는 `launch.log` 전체에서 `start pose check on`을 찾는다. 판마다 그 줄이 `[pode_fsm-N]` · `[podeK.pode_fsm]` 로봇 줄인지 확인한다(traceback이나 다른 출력에 들어 있으면 그 판은 버림으로 보고 `_r`로 판정한다).
2. L4(D 판): 도구는 `robots not IDLE after`만 본다. 기준은 `robots not IDLE after 180 s`다. D 판 로그의 그 줄이 180 s인지 확인한다.
