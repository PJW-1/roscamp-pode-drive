#!/usr/bin/env bash
# D29 판 빌드: 커밋된 HEAD를 ~/gg_build/clean-edge-1217/src에 풀고, 키트 make_params.py의 함수로 사본 nav2_params.yaml의
# AMCL alpha1 ~ 4만 0.05로 바꾼 뒤(실물 AMCL_ALPHA=0.05와 같은 키) 빌드한다. 저장소 파일은 바꾸지 않는다.
set -eu
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=$(git -C "$HERE" rev-parse --show-toplevel)
B=${B:-$HOME/gg_build/clean-edge-1217}
ALPHA=0.05
mkdir -p "$B"
rm -rf "${B:?}/src" "$B/install" "$B/build" "$B/SHA"
mkdir "$B/src"
git -C "$W" archive HEAD | tar -x -C "$B/src"
python3 - "$B/src" "$ALPHA" <<'PY'
import sys
from pathlib import Path
src = Path(sys.argv[1])
sys.path.insert(0, str(src / "tools/real_pode"))
import make_params as mp
p = src / "pode/pode_nav_config/params/nav2_params.yaml"
p.write_text(mp.with_amcl_alpha(p.read_text(encoding="utf-8"), mp.checked_amcl_alpha(sys.argv[2])), encoding="utf-8")
PY
diff "$W/pode/pode_nav_config/params/nav2_params.yaml" "$B/src/pode/pode_nav_config/params/nav2_params.yaml" > "$B/amcl_alpha.diff" || true
cat "$B/amcl_alpha.diff"
set +u
# shellcheck disable=SC1091
source "$HERE/env.sh"
set -u
cd "$B"
nice -n 10 colcon build --base-paths "$B/src" --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim --packages-skip-regex 'learning.*' --parallel-workers 2 > "$B/build.log" 2>&1 \
  || { tail -20 "$B/build.log"; exit 1; }
git -C "$W" rev-parse HEAD > "$B/SHA"
tail -3 "$B/build.log"; cat "$B/SHA"
