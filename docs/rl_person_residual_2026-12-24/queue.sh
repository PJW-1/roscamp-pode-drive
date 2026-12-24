#!/usr/bin/env bash
# 규칙 위의 보정 학습 (문서 ../rl_person_residual_2026-12-24.md). 한 번마다 무거운 작업 잠금을 잡았다 놓는다.
#   bash docs/rl_person_residual_2026-12-24/queue.sh <커밋> rule|smoke|learn|zero|eval ...
# rule: 규칙의 성적 (장면 넷 x seed 둘, 그리고 마주 오는 사람은 3초 서기도). smoke: 256 env x 20회로 배선만.
# zero: 학습 전 (model_0) 이 규칙과 같은지 (rule 과 smoke 뒤). learn: 본 학습 둘 (seed 1 · 2), zero 가 같아야 시작한다. eval: 배운 보정 (마지막 체크포인트).
# 소스는 <커밋>을 얼려 쓴다. 끝난 것은 건너뛰고, 끝나지 않은 폴더가 있으면 멈춘다 (../rl_person_fusion_2026-12-23/common.sh).
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
SHA=$(git -C "$HERE" rev-parse "${1:?commit}^{commit}") || exit 2
shift
ROOT=${ROOT:-/d/isaac/runs/person_residual/res_1224}
cd "$HERE" || exit 2
# shellcheck source=../rl_person_fusion_2026-12-23/common.sh
. "$HERE/../rl_person_fusion_2026-12-23/common.sh"
CELL_carry_along="$CELL_carry_xcross --set mover_along_prob=1"
CELL_clean_along="$CELL_clean_xcross --set mover_along_prob=1"
CELLS="carry_along clean_along carry_xcross clean_xcross"
RES="--set fusion_obs=1 --set person_residual=1"
MIX="$EVAL $X $RES --set ego_cleaner=2 --set mover_along_prob=0.5 --set w_collision=-100 --set w_person_collision=-100 \
--set w_near_wall=0 --set w_action_rate=-0.05 --set wait_free_m=0.65"
train() {  # 이름, seed, env 수, 반복 수
  # shellcheck disable=SC2086
  step "$1" run.json "$SM/train.py" --num_envs "$3" --max_iterations "$4" --seed "$2" --symmetry aug $MIX
}
rule() {  # 장면, 방식, seed
  local arm
  case $2 in table) arm="--person_table track" ;; stop3) arm="--person_path_stop 0.65,0.12,0.5,3.0" ;; esac
  # shellcheck disable=SC2086
  play "$1_$2_s$3" "$PV21/t_r0vp_s1/model_2343.pt" "$1" "$3" --policy track $arm  # --policy track: 체크포인트는 쓰지 않는다
}
last() { cygpath -m "$(ls -1v "$R/$1"/model_*.pt | tail -1)"; }
for stage in "$@"; do
  case $stage in
    rule)
      for s in 11 12; do
        for c in $CELLS; do rule "$c" table "$s" || exit 1; done
        for c in carry_along clean_along; do rule "$c" stop3 "$s" || exit 1; done
      done ;;
    smoke) train chk 3 256 20 && "$PY" "$SM/residual_ppo.py" "$(cygpath -m "$R/chk/run.json")" && echo "src=$SHA" > "$R/chk/.checked" || exit 1 ;;
    learn)
      [ "$(cat "$R/chk/.checked" 2>/dev/null)" = "src=$SHA" ] || { echo "run smoke on this commit first"; exit 2; }
      [ "$(cat "$R/chk/.same" 2>/dev/null)" = "src=$SHA" ] || { echo "run rule and zero on this commit first: the untrained correction must equal the rule"; exit 2; }
      for k in 1 2; do train "res_s$k" "$k" 4096 "${ITER:-500}" || exit 1; done ;;
    zero)
      # shellcheck disable=SC2086
      for c in $CELLS; do play "${c}_zero_s11" "$(cygpath -m "$R/chk/model_0.pt")" "$c" 11 $RES || exit 1; done
      python "$(cygpath -m "$HERE/judge.py")" "$(cygpath -m "$R")" zero && echo "src=$SHA" > "$R/chk/.same" || exit 1 ;;
    eval)
      # shellcheck disable=SC2086
      for k in 1 2; do for c in $CELLS; do play "${c}_res_s1$k" "$(last "res_s$k")" "$c" "1$k" $RES || exit 1; done; done ;;
    *) echo "unknown stage $stage"; exit 2 ;;
  esac
done
