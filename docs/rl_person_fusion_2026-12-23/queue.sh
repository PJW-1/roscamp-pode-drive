#!/usr/bin/env bash
# 대응표 규칙의 Isaac 판정(문서 2.3절): 장면 3 x 방식 4 x seed 2 = 24번. 한 번마다 무거운 작업 잠금을 잡았다 놓는다.
#   bash docs/rl_person_fusion_2026-12-23/queue.sh <커밋> [seed ...]
# 소스는 <커밋>을 얼려 쓴다(ROOT/src_<sha12>). 끝난 것은 건너뛰고, 끝나지 않은 폴더가 있으면 다시 쓰지 않고 멈춘다.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
SHA=$(git rev-parse "${1:?commit}^{commit}") || exit 2
shift
ROOT=${ROOT:-/d/isaac/runs/person_fusion/rule_1224}
# shellcheck source=common.sh
. "$HERE/common.sh"
ARM_none=
ARM_stop3="--person_path_stop 0.65,0.12,0.5,3.0"
ARM_table="--person_table track"
ARM_movers="--person_table movers"
[ $# = 0 ] && set -- 11 12
for seed in "$@"; do
  for cell in ${CELLS:-carry_xcross clean_xcross carry_demo1b}; do
    for arm in ${ARMS:-none stop3 table movers}; do
      rule=ARM_$arm
      # shellcheck disable=SC2086
      play "${cell}_${arm}_s$seed" "$PV21/t_r0vp_s1/model_2343.pt" "$cell" "$seed" --policy track ${!rule} || exit 1  # --policy track: 체크포인트는 쓰지 않는다
    done
  done
done
