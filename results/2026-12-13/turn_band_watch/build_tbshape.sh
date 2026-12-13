#!/usr/bin/env bash
# 곡선 지수(turn_band_shape)가 든 TurnBandShim 설치본 ~/gg_build/tbshape를 만든다(사용자 12-13 14:45 지시 1).
# 어제 판 설치본 ~/gg_build/turnband는 건드리지 않는다: 처음 한 번 그것을 복사하고, pode_turn_band 하나만 이 worktree에서 다시 빌드한다
# (어제 설치본도 같은 식으로 pode_turn_band만 다시 빌드했다: ~/gg_build/turnband/log). 다른 패키지는 어제 설치본과 같다.
# 칸 2(~/ros2camp/.heavy_run.lock2)를 잡고 nice 19 · 코어 0-3 · 작업자 1 · make -j2로 돈 뒤 gtest를 돌린다.
#   bash build_tbshape.sh        # 빌드 + 시험. 끝 코드 0이면 둘 다 통과
set -eu
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
SRC=$HOME/gg_build/turnband
DST=${TB_BUILD:-$HOME/gg_build/tbshape}  # watch_tb.sh와 같은 이름
if [ ! -d "$DST" ]; then
  cp -a "$SRC" "$DST"
  rm -rf "$DST/build/pode_turn_band" "$DST/install/pode_turn_band"
fi
set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$DST/install/local_setup.bash"; set -u
MAKEFLAGS=-j2 HEAVY_SLOT_ONLY=2 bash "$HOME/ros2camp/heavy_slot.sh" nice -n 19 taskset -c 0-3 bash -c '
  set -e
  colcon build --base-paths "$1/pode/pode_turn_band" --build-base "$2/build" --install-base "$2/install" \
    --packages-select pode_turn_band --parallel-workers 1 --event-handlers console_direct- --cmake-args -DBUILD_TESTING=ON
  colcon test --base-paths "$1/pode/pode_turn_band" --build-base "$2/build" --install-base "$2/install" \
    --packages-select pode_turn_band --event-handlers console_direct- > "$2/test_pode_turn_band.log" 2>&1 || true
  colcon test-result --test-result-base "$2/build/pode_turn_band" --verbose
' build_tbshape "$REPO" "$DST"
