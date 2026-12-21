#!/usr/bin/env bash
# 3단계 고정 사본: REV(기본 HEAD)의 트리 전체를 D:/isaac/runs/store_arena/esc21/src_<sha12>에 푼다.
# 학습과 평가 넷(기존 · 룰 후진 · 새 정책 seed 1 · 2)이 모두 같은 코드에서 돌게 한다. 지금 가지의 지도를 그대로 쓴다.
# 사용(저장소 안에서): bash results/2026-12-21/isaac_escape/esc_freeze.sh [REV]
set -eu
SHA=$(git rev-parse "${1:-HEAD}^{commit}")
D=${ESC21:-/d/isaac/runs/store_arena/esc21}/src_${SHA:0:12}
if [ -f "$D/SOURCE_SHA" ]; then
  [ "$(cat "$D/SOURCE_SHA")" = "$SHA" ] || { echo "$D holds another commit"; exit 2; }
  echo "$D"; exit 0
fi
[ -e "$D" ] && { echo "$D exists without SOURCE_SHA: remove it first"; exit 2; }
mkdir -p "$D"
git archive --format=tar "$SHA" | tar -x -C "$D"
echo "$SHA" > "$D/SOURCE_SHA"
echo "$D"
