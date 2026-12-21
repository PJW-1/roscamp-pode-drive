#!/usr/bin/env bash
# Frozen copy for the person velocity runs: the whole tree of the d12 source (BASE, default ec42f744 =
# D:/isaac/runs/store_arena/d12/src_ec42f7445619) with learning/ replaced by learning/ of REV.
# Everything outside learning/ (fleet map yaml, fleet_core, fleet_gz_sim, nav_speed.yaml) then stays as in
# d12, so scenes match the d12 evaluations (paired SE). integ/real-1218 changed fleet_map_v7.yaml and
# fleet_core.fleet_map since then: taking them from REV would change the arena.
# Use (inside the repo): bash docs/rl_person_velocity_2026-12-21/freeze.sh [REV, default HEAD]
#   -> /d/isaac/runs/store_arena/pv21/src_<rev sha12>  (SOURCE_SHA = REV, BASE_SHA = BASE)
set -eu
REV=${1:-HEAD}
BASE=ec42f744561965a236766d128117d86c0734c61d  # fixed: the d12 frozen source (queue.sh checks it)
SHA=$(git rev-parse "$REV^{commit}")
BSHA=$(git rev-parse "$BASE^{commit}")
D=${PV21:-/d/isaac/runs/store_arena/pv21}/src_${SHA:0:12}
if [ -f "$D/SOURCE_SHA" ]; then
  [ "$(cat "$D/SOURCE_SHA")" = "$SHA" ] && [ "$(cat "$D/BASE_SHA")" = "$BSHA" ] \
    || { echo "$D holds another commit"; exit 2; }
  echo "$D"
  exit 0
fi
[ -e "$D" ] && { echo "$D exists without SOURCE_SHA: remove it first"; exit 2; }
mkdir -p "$D"
git archive --format=tar "$BSHA" | tar -x -C "$D"
rm -rf "$D/learning"
git archive --format=tar "$SHA" learning | tar -x -C "$D"
echo "$BSHA" > "$D/BASE_SHA"
echo "$SHA" > "$D/SOURCE_SHA"
echo "$D"
