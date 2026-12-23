#!/usr/bin/env bash
# 융합 입력으로 학습(문서 3절). 한 번마다 무거운 작업 잠금을 잡았다 놓는다.
#   bash docs/rl_person_fusion_2026-12-23/train_queue.sh <커밋> smoke|learn|eval|base [imit|reward] [carry|clean|both]
# smoke: 256 env x 20회로 배선만. learn: 본 학습 둘(seed 1 · 2). eval: 배운 정책을 네 장면에서. base: 견줄 시작 정책과 "시작 정책 + 표".
# SEEDS=1: learn을 seed 하나만 돌린다(두 학습 사이에 다른 작업이 자리를 쓸 수 있게).
# imit: 표를 선생으로 따라 배우기, reward: 보상으로 학습. both: 운반 · 청소 경로를 섞어 정책 하나, carry · clean: 그 로봇만.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
SHA=$(git rev-parse "${1:?commit}^{commit}") || exit 2
STAGE=${2:?stage} HOW=${3:-imit} WHO=${4:-both}
ROOT=${ROOT:-/d/isaac/runs/person_fusion/learn_1224}
# shellcheck source=common.sh
. "$HERE/common.sh"
START=/d/isaac/runs/person_fusion/start  # widen_checkpoint.py --add_fusion 으로 만든 시작점(새 칸의 가중치 0: 답이 같다)
case $WHO in both) EGO=2 ;; clean) EGO=1 ;; carry) EGO=0 ;; *) echo "unknown robot $WHO"; exit 2 ;; esac
MIX="$OBS --set fusion_obs=1 --set ego_cleaner=$EGO --set speed_cap_range=0.08,0.16 --set w_action_rate=-0.05 --set w_w_flip=-0.5 \
--set robot_max=2 --set robot_priority_prob=0.5 --set handover_start_prob=0.15 --set near_wall_m=0.08 --set w_near_wall=-0.2 \
--set obstacle_demo_share=0.5 --set mover_cross_prob=0.5 --set robot_cleaner_prob=0.5 --set mover_splus_prob=0.6 \
--set approach_m=0.4 --set w_approach_far=-0.2 --set w_approach=-2 --set wait_free_m=0.65 --set w_person_collision=-100"
case $HOW in imit) LEARN="--imitate_table" ;; reward) LEARN="--init_std 0.3 --symmetry aug" ;; *) echo "unknown way $HOW"; exit 2 ;; esac
train() {  # 이름, seed, 시작점, env 수, 반복 수
  # shellcheck disable=SC2086
  step "$1" run.json "$SM/train.py" --num_envs "$4" --max_iterations "$5" --seed "$2" --init "$(cygpath -m "$3")" $LEARN $MIX
}
last() { cygpath -m "$(ls -1v "$1"/model_*.pt | tail -1)"; }
case $STAGE in
  smoke)
    train "chk_${HOW}_$WHO" 3 "$START/r0vpf_s1.pt" 256 20 || exit 1
    [ "$HOW" = reward ] || "$PY" "$SM/band_imitation.py" "$(cygpath -m "$R/chk_${HOW}_$WHO/run.json")" || { echo "the wiring check failed"; exit 1; }
    echo "src=$SHA" > "$R/chk_${HOW}_$WHO/.checked" ;;
  learn)
    [ "$(cat "$R/chk_${HOW}_$WHO/.checked" 2>/dev/null)" = "src=$SHA" ] || { echo "run smoke on this commit first"; exit 2; }
    for k in ${SEEDS:-1 2}; do train "t_${HOW}_${WHO}_s$k" "$k" "$START/r0vpf_s$k.pt" 4096 300 || exit 1; done ;;
  eval)
    case $WHO in clean) cells=clean_xcross ;; carry) cells="carry_xcross carry_demo1 carry_aisle" ;; *) cells="carry_xcross clean_xcross carry_demo1 carry_aisle" ;; esac
    for k in 1 2; do for cell in $cells; do
      play "${cell}_${HOW}_${WHO}_s1$k" "$(last "$R/t_${HOW}_${WHO}_s$k")" "$cell" "1$k" --set fusion_obs=1 || exit 1
    done; done ;;
  base)
    for k in 1 2; do for cell in carry_xcross carry_demo1 carry_aisle; do
      ck=$(cygpath -m "$START/r0vpf_s$k.pt")
      play "${cell}_start_s1$k" "$ck" "$cell" "1$k" --set fusion_obs=1 || exit 1
      play "${cell}_teacher_s1$k" "$ck" "$cell" "1$k" --set fusion_obs=1 --person_table track || exit 1
    done; done ;;
  *) echo "unknown stage $STAGE"; exit 2 ;;
esac
