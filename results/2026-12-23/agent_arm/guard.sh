#!/usr/bin/env bash
# guard.sh <turns.sh의 PID>: 그 셸이 죽으면 가장 새 판에서 아직 도는 프로그램을 멈춘다.
# Claude Code가 메모리 부족으로 셸을 죽이면 run.sh의 trap이 돌지 못해, 잠금은 풀렸는데 gz sim만 9 GB를 쥔 채 남았다(12-23 13:04)
while kill -0 "$1" 2>/dev/null; do sleep 2; done
f=$(ls -t "$GZ_OUT"/*/pids.txt 2>/dev/null | head -1); [ -n "$f" ] || exit 0
! grep -q "^end:" "$(dirname "$f")/meta.txt" || exit 0  # 끝까지 돈 판이다
echo "$(date +%T) the shell is gone: stopping $(dirname "$f")"
stop() { # PID가 이 판의 프로그램일 때만
  { tr '\0' ' ' < "/proc/$2/cmdline"; } 2>/dev/null | grep -qE "agent_gz/|agent_pick/|gz\.launch\.py|$(dirname "$f")" || return 0
  kill "-$1" -- "-$2"; for _ in $(seq 20); do kill -0 "$2" 2>/dev/null || return 0; sleep 1; done; kill -KILL -- "-$2"; }
for k in inject monitor launch gate; do stop INT "$(grep -oE "$k [0-9]+" "$f" | head -1 | cut -d' ' -f2)" & done
stop TERM "$(grep -oE "bag [0-9]+" "$f" | head -1 | cut -d' ' -f2)" & wait
echo "$(date +%T) stopped"
