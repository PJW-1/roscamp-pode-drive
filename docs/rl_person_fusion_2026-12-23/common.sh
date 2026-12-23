# queue.sh · train_queue.sh가 함께 쓰는 것(source 한다). SHA: 얼려 쓸 커밋, ROOT: 결과 폴더
REPO=$(git rev-parse --show-toplevel) || exit 2
SRC=$ROOT/src_${SHA:0:12}  # 잠금 도구(gpu_run.sh)만은 저장소의 것을 쓴다: C 드라이브 경로만 다룬다
if [ ! -f "$SRC/SOURCE_SHA" ]; then
  [ -e "$SRC" ] && { echo "$SRC exists without SOURCE_SHA"; exit 2; }
  mkdir -p "$SRC" && git -C "$REPO" archive --format=tar "$SHA" learning pc sim pode config | tar -x -C "$SRC" || exit 2
  echo "$SHA" > "$SRC/SOURCE_SHA"
fi
PY=${PY:-/d/isaac/IsaacLab/.venv/Scripts/python.exe}
PV21=D:/isaac/runs/store_arena/pv21  # 읽기만 한다
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
S=$SRC/learning/store_arena
SM=$(cygpath -m "$S") R=$ROOT/runs
OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4 \
--set vision_obs=1 --set person_vel_obs=1"
EVAL="$OBS --set speed_cap_range=0.12,0.12 --set mover_kinds=person"
X="--set robot_max=0 --set mover_splus_prob=1 --set mover_splus_only=1"
CELL_carry_xcross="$EVAL $X"
CELL_clean_xcross="$EVAL $X --set ego_cleaner=1"
DEMO="--set robot_max=2 --set robot_min=2 --set robot_cleaner_prob=1 --set mover_prob=1.0 --set mover_cross_prob=1.0 \
--set obstacle_demo_share=1 --set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"
CELL_carry_demo1b="$EVAL $DEMO --set robot_priority_prob=0 --set obstacle_demo_keep_path=0"
CELL_carry_demo1="$EVAL $DEMO --set robot_priority_prob=0.5"
CELL_carry_aisle="$EVAL --set robot_max=0 --set mover_prob=0 --set obstacle_demo_share=1 --set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"
step() {  # 이름, 있어야 할 결과 파일, 명령...: 잠금을 잡고 한 번 돌린다. 끝난 것은 건너뛰고, 다른 커밋의 것이나 끝나지 않은 폴더가 있으면 멈춘다
  local tag=$1 out=$2 O=$R/$1 start rc; shift 2
  if [ -f "$O/.done" ]; then
    [ "$(cat "$O/.done")" = "src=$SHA" ] || { echo "$O was run from another commit: $(cat "$O/.done")"; exit 2; }
    echo "$tag skip (done)"; return 0
  fi
  [ -e "$O" ] && { echo "$O exists without .done"; exit 2; }
  mkdir -p "$O"
  start=$(date +%s)
  bash "$REPO/learning/gpu_run.sh" "person-fusion $tag" "$PY" "$@" --out "$(cygpath -m "$O")" --viz none < /dev/null > "$O/stdout.log" 2>&1
  rc=$?
  [ $rc = 0 ] && [ -s "$O/$out" ] && echo "src=$SHA" > "$O/.done"
  echo "$tag exit=$rc wall_s=$(($(date +%s) - start)) end=$(date -Iseconds) src=$SHA" | tee -a "$ROOT/queue_status.txt"
  [ -f "$O/.done" ]
}
play() {  # 이름, 체크포인트, 장면, seed, 더 줄 인자...
  local tag=$1 ck=$2 cell=CELL_$3 seed=$4; shift 4
  # shellcheck disable=SC2086
  step "$tag" episodes.npz "$SM/play.py" --checkpoint "$ck" --num_envs "${NUM:-2048}" --episodes 1 --seed "$seed" --track 512 ${!cell} "$@"
}
mkdir -p "$R"
cd /d/isaac/IsaacLab || exit 2
