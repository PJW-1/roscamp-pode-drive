#!/usr/bin/env bash
# 대응표 규칙의 Isaac 판정(문서 2.3절): 장면 3 x 방식 4 x seed 2 = 24번. 한 번마다 무거운 작업 잠금을 잡았다 놓는다.
#   bash docs/rl_person_fusion_2026-12-23/queue.sh <커밋> [seed ...]
# 소스는 <커밋>을 얼려 쓴다(ROOT/src_<sha12>). 끝난 것은 건너뛰고, 끝나지 않은 폴더가 있으면 다시 쓰지 않고 멈춘다.
set -u
REPO=$(git rev-parse --show-toplevel) || exit 2
SHA=$(git rev-parse "${1:?commit}^{commit}") || exit 2
shift
ROOT=${ROOT:-/d/isaac/runs/person_fusion/rule_1224}
NUM=${NUM:-2048}
SRC=$ROOT/src_${SHA:0:12}
if [ ! -f "$SRC/SOURCE_SHA" ]; then
  [ -e "$SRC" ] && { echo "$SRC exists without SOURCE_SHA"; exit 2; }
  mkdir -p "$SRC" && git -C "$REPO" archive --format=tar "$SHA" learning pc sim | tar -x -C "$SRC" || exit 2
  echo "$SHA" > "$SRC/SOURCE_SHA"
fi
PY=${PY:-/d/isaac/IsaacLab/.venv/Scripts/python.exe}
CK=D:/isaac/runs/store_arena/pv21/t_r0vp_s1/model_2343.pt  # 읽기만 한다: --policy track 은 정책을 쓰지 않는다
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
S=$SRC/learning/store_arena
OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4 \
--set vision_obs=1 --set person_vel_obs=1 --set speed_cap_range=0.12,0.12 --set mover_kinds=person"
X="--set robot_max=0 --set mover_splus_prob=1 --set mover_splus_only=1"
CELL_carry_xcross="$OBS $X"
CELL_clean_xcross="$OBS $X --set ego_cleaner=1"
CELL_carry_demo1b="$OBS --set robot_max=2 --set robot_min=2 --set robot_cleaner_prob=1 --set robot_priority_prob=0 \
--set mover_prob=1.0 --set mover_cross_prob=1.0 --set obstacle_demo_share=1 --set obstacle_demo_aisle_prob=1 \
--set obstacle_demo_counts=1,1 --set obstacle_demo_keep_path=0"
ARM_none=
ARM_stop3="--person_path_stop 0.65,0.12,0.5,3.0"
ARM_table="--person_table track"
ARM_movers="--person_table movers"
[ $# = 0 ] && set -- 11 12
mkdir -p "$ROOT/runs"
cd /d/isaac/IsaacLab || exit 2
for seed in "$@"; do
  for cell in ${CELLS:-carry_xcross clean_xcross carry_demo1b}; do
    for arm in ${ARMS:-none stop3 table movers}; do
      tag=${cell}_${arm}_s$seed
      O=$ROOT/runs/$tag
      if [ -f "$O/.done" ]; then
        [ "$(cat "$O/.done")" = "src=$SHA" ] || { echo "$O was run from another commit: $(cat "$O/.done")"; exit 2; }
        echo "$tag skip (done)"; continue
      fi
      [ -e "$O" ] && { echo "$O exists without .done"; exit 2; }
      mkdir -p "$O"
      cargs=CELL_$cell rule=ARM_$arm
      start=$(date +%s)
      # shellcheck disable=SC2086
      bash "$S/../gpu_run.sh" "person-fusion $tag" "$PY" "$(cygpath -m "$S")/play.py" --checkpoint "$CK" --out "$(cygpath -m "$O")" \
        --viz none --num_envs "$NUM" --episodes 1 --seed "$seed" --track 512 --policy track ${!rule} ${!cargs} \
        < /dev/null > "$O/stdout.log" 2>&1
      rc=$?
      [ $rc = 0 ] && [ -s "$O/eval.json" ] && [ -s "$O/episodes.npz" ] && echo "src=$SHA" > "$O/.done"
      echo "$tag exit=$rc wall_s=$(($(date +%s) - start)) end=$(date -Iseconds) src=$SHA" | tee -a "$ROOT/queue_status.txt"
      [ -f "$O/.done" ] || exit 1
    done
  done
done
