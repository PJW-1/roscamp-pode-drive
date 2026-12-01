#!/usr/bin/env bash
# 커밋 하나를 고정 사본으로 푼다: D:/isaac/runs/store_arena/d12/src_<sha 12자>/ (SOURCE_SHA 에 전체 SHA).
# 큐 (queue.sh) 는 이 사본에서만 돌아서, 돌리는 중에 작업 폴더를 고쳐도 판에 영향이 없다.
# 사용 (저장소 안에서): bash docs/rl_vision_d_stage_2026-12-02/freeze.sh [커밋, 기본 HEAD]
set -eu
REV=${1:-HEAD}
SHA=$(git rev-parse "$REV^{commit}")
D=${D12:-/d/isaac/runs/store_arena/d12}/src_${SHA:0:12}
if [ -f "$D/SOURCE_SHA" ]; then
  [ "$(cat "$D/SOURCE_SHA")" = "$SHA" ] || { echo "$D holds another commit"; exit 2; }
  echo "$D"
  exit 0
fi
[ -e "$D" ] && { echo "$D exists without SOURCE_SHA: remove it first"; exit 2; }
mkdir -p "$D"
git archive --format=tar "$SHA" | tar -x -C "$D"
echo "$SHA" > "$D/SOURCE_SHA"
echo "$D"
