#!/usr/bin/env bash
# Runs of docs/rl_person_wait_2026-12-22.md. No lock here: wrap it with the GPU lock holder, from a copy of the
# scripts on drive C (gpu_run.sh cannot find wsl_hold.sh on drive D):
#   bash <copy>/gpu_run.sh "<owner>" bash <copy>/queue.sh <SRC> smoke|diag|r3 [r3a_s1 r3b_s1 ...]
#   ... queue.sh <SRC> more r3b600_s1 [r3b600_s2 r3b900_s1 r3b900_s2]
# SRC = frozen copy: PV21=/d/isaac/runs/store_arena/r3_1222 bash docs/rl_person_velocity_2026-12-21/freeze.sh
# smoke: 20 iterations with 256 envs per candidate. diag: x_cross evaluations of the two 12-22 speed policies.
# r3: 300 iterations per run, then x_cross, demo1, aisle; arguments, start checkpoint and seeds of pv21.
# more: 300 more iterations with the same arguments and seed, resumed (weights and optimizer) from the last model of
# the chunk before (r3b -> r3b600 -> r3b900), then the same three evaluations. docs/rl_person_band_2026-12-22.md 1.
# band_try: 1024 envs, seed 11, x_cross with the strip rule (wiring and settings only, not judged).
# band: the strip rule on the two speed policies, x_cross, demo1, aisle; same document, 2. Runs: ruleT_s1 ruleT_s2 (true
# person state) ruleN_s1 ruleN_s2 (the detections the policy gets). Use ROOT=/d/isaac/runs/store_arena/band_1222.
# teach: the strip rule as the teacher (true person state, the person rests at least 0.5 s at an end), the same three
# evaluations, strict judge; docs/rl_band_imitation_2026-12-22.md. Use ROOT=/d/isaac/runs/store_arena/im_1222/teach.
# imit_smoke: 20 imitation iterations with 256 envs, seed 3 (wiring only). imit: 300 iterations that imitate ruleR from the
# r0vp checkpoint of the same seed, three evaluations with the teacher's view recorded (watch), strict judge. imit_ppo: 300
# PPO iterations with the r3b arguments from the last imitation model, only when the judge says ppo_next. Same document,
# 3 and 4; imit needs a passed teacher (ROOT/teach) and a passed imit_smoke of the same copy. Use ROOT=/d/isaac/runs/store_arena/im_1222. Runs: ia_s1 ia_s2, iap_s1 iap_s2.
# mem_try: the last-seen-person cells (docs/rl_band_memory_2026-12-23.md), only when ia failed the way that document names.
# Three short runs (1024 envs, 150 iterations, seed 3) and x_cross with 1024 envs, seed 11: mem (new cells, squared error),
# memH (new cells, Huber), H (old cells, Huber), and r0vp_s1 for comparison. They only choose the loss, by the written rule.
# mem: 300 iterations like imit with the new cells and the loss that mem_try of the same copy chose (pick.json); three
# evaluations, strict judge. mem_ppo: as imit_ppo. Order and refusals: test_mem_queue.sh.
# Use ROOT=/d/isaac/runs/store_arena/mem_1223. Runs: im_s1 im_s2, imp_s1 imp_s2.
# teach16: the teacher that waits 16 cm before the strip (docs/rl_band_teacher16_2026-12-23.md): ruleW_s1 ruleW_s2 like teach,
# plus band_seen.py (the person in view where it lets go). Writes teach16_ok only when both pass.
# imit16_smoke, imit16: like imit_smoke and imit with that teacher, only after teach16_ok: chk_ib, ib_s1 ib_s2.
# Use ROOT=/d/isaac/runs/store_arena/t16_1223. Order and refusals: test_t16_queue.sh.
# A finished step is skipped. A folder that exists without a finished step is never reused: the queue stops, and the
# run needs another result folder (ROOT=...) - user, 2026-12-22.
set -u
SRC=${1:?frozen source dir (freeze.sh)}
STAGE=${2:?smoke, diag, r3, more, band_try, band, teach, imit_smoke, imit, imit_ppo, mem_try, mem, mem_ppo, teach16, imit16_smoke or imit16}
shift 2
SRC=$(cd "$SRC" && pwd) || exit 2
[ -f "$SRC/SOURCE_SHA" ] && [ -f "$SRC/BASE_SHA" ] || { echo "$SRC: make it with freeze.sh"; exit 2; }
D12_SHA=ec42f744561965a236766d128117d86c0734c61d
[ "$(cat "$SRC/BASE_SHA")" = "$D12_SHA" ] || { echo "$SRC is not built on the d12 source $D12_SHA"; exit 2; }
SHA=$(cat "$SRC/SOURCE_SHA")
S=$SRC/learning/store_arena
PY=${PY:-/d/isaac/IsaacLab/.venv/Scripts/python.exe}
ROOT=${ROOT:-/d/isaac/runs/store_arena/r3_1222}
PV21=/d/isaac/runs/store_arena/pv21  # read only
INIT=$PV21/init_demohistsym_vision_pvel_1bcd2cfe5032.pt  # the stage 4 start checkpoint, same file
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
INIT_SHA=877958152ce843300f54bb563f21ff8bed20c4a084cb56e86e6b3119fb304321
echo "$INIT_SHA *$INIT" | sha256sum -c --status || { echo "$INIT is missing or not the pv21 start checkpoint"; exit 2; }

OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4"
BASE="$OBS --set speed_cap_range=0.08,0.16 --set w_action_rate=-0.05 --set w_w_flip=-0.5 \
--set robot_max=2 --set robot_priority_prob=0.5 --set handover_start_prob=0.15 --set near_wall_m=0.08 \
--set w_near_wall=-0.2 --set obstacle_demo_share=0.5 --set mover_cross_prob=0.5 --set robot_cleaner_prob=0.5 \
--set mover_splus_prob=0.3 --set vision_obs=1 --set person_vel_obs=1"
for k in 1 2; do
  grep -qF "\"sets\": \"$BASE\"" "$PV21/t_r0vp_s$k/pv21_meta.json" || { echo "training arguments differ from pv21"; exit 2; }
done
SEES="--set vision_obs=1 --set person_vel_obs=1"
CELL_xcross="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_kinds=person \
--set mover_splus_prob=1 --set mover_splus_only=1"
CELL_demo1="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=2 --set robot_min=2 --set robot_cleaner_prob=1 \
--set robot_priority_prob=0.5 --set mover_kinds=person --set mover_prob=1.0 --set mover_cross_prob=1.0 \
--set obstacle_demo_share=1 --set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"
CELL_aisle="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_prob=0 --set obstacle_demo_share=1 \
--set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"
R3="--set approach_m=0.4 --set w_approach_far=-0.2 --set w_approach=-2 --set wait_free_m=0.65"
cand_sets() {
  case "$1" in
    r3a) echo "$R3 --set w_person_collision=-50" ;;
    r3b) echo "$R3 --set w_person_collision=-100" ;;
    *) return 1 ;;
  esac
}
last_model() { ls -1v "$1"/model_*.pt 2>/dev/null | tail -1; }

case "$STAGE" in
  smoke) R=$ROOT/smoke_${SHA:0:12} ;;
  diag) R=$ROOT/diag ;;
  r3 | more) R=$ROOT/runs ;;
  band_try) R=$ROOT/try_${SHA:0:12} ;;
  band | teach | imit | imit_ppo | mem | mem_ppo | teach16 | imit16) R=$ROOT/runs ;;
  mem_try) R=$ROOT/try_${SHA:0:12} ;;
  imit_smoke) R=$ROOT/smoke_${SHA:0:12} ;;
  imit16_smoke) R=$ROOT/smoke16_${SHA:0:12} ;;
  *) echo "smoke, diag, r3, more, band_try, band, teach, imit_smoke, imit, imit_ppo, mem_try, mem, mem_ppo, teach16, imit16_smoke or imit16"; exit 2 ;;
esac
mkdir -p "$R"
if [ -f "$R/SOURCE_SHA" ] && [ "$(cat "$R/SOURCE_SHA")" != "$SHA" ]; then
  echo "$R has runs from another source copy: use another ROOT"; exit 2
fi
echo "$SHA" > "$R/SOURCE_SHA"

step() {  # tag, result file or glob, command...
  local tag=$1 out=$2; shift 2
  if [ -f "$R/$tag/.done" ]; then echo "$tag skip (done)"; return 0; fi
  [ -e "$R/$tag" ] && { echo "$R/$tag exists but is not finished: use another ROOT"; exit 2; }
  mkdir "$R/$tag"
  local start rc; start=$(date +%s)
  "$@" < /dev/null > "$R/$tag/stdout.log" 2>&1
  rc=$?
  # shellcheck disable=SC2086
  if [ $rc = 0 ] && ! ls "$R/$tag"/$out > /dev/null 2>&1; then rc=99; fi  # ended without its result file
  [ $rc = 0 ] && touch "$R/$tag/.done"
  echo "$tag exit=$rc wall_s=$(( $(date +%s) - start )) end=$(date -Iseconds) src=$SHA" | tee -a "$R/queue_status.txt"
  return $rc
}
play() {  # tag, checkpoint, arguments...
  local tag=$1 ck=$2; shift 2
  step "$tag" eval.json "$PY" "$S/play.py" --out "$R/$tag" --viz none --checkpoint "$ck" --num_envs 4096 --episodes 1 --seed 7 "$@"
}
train() {  # tag, seed, envs, iterations, candidate
  local tag=$1 seed=$2 envs=$3 iters=$4 sets
  sets=$(cand_sets "$5") || { echo "unknown candidate $5"; exit 2; }
  # shellcheck disable=SC2086
  step "$tag" "model_*.pt" "$PY" "$S/train.py" --out "$R/$tag" --viz none --num_envs "$envs" --max_iterations "$iters" \
    --seed "$seed" --init "$INIT" --init_std 0.3 --symmetry aug $BASE $sets
}
evals() {  # run name, checkpoint (default: its last model), extra arguments: the three evaluations
  local cell cargs rc=0
  for cell in xcross demo1 aisle; do
    eval "cargs=\$CELL_$cell"
    # shellcheck disable=SC2086
    play "e_$1_$cell" "${2:-$(last_model "$R/t_$1")}" $cargs $SEES ${3:-} || rc=1
  done
  return $rc
}
TEACHER=rest_s=0.5
case "$STAGE" in *16*) TEACHER=rest_s=0.5,stop_m=0.16,blind_m=0.08 ;; esac
TRACK="--track 256"  # robots whose way is saved: enough waits to tell a share
imitate() {  # tag, seed, envs, iterations, start checkpoint (its actor answers where the rule does not hold), extra arguments
  local out="model_$((2343 + $4 - 1)).pt"
  # shellcheck disable=SC2086,SC2046
  step "$1" "$out" "$PY" "$S/train.py" --out "$R/$1" --viz none --num_envs "$3" --max_iterations "$4" --seed "$2" \
    --init "$5" --imitate_band "$TEACHER" $BASE $(cand_sets r3b) ${6:-}
}
MEM="--set person_mem_obs=1"
mem_start() {  # seed -> the r0vp checkpoint of that seed with the four new cells (weights 0: same answers)
  local out=$R/init_mem_s$1.pt  # in the folder of this copy's runs
  # shellcheck disable=SC2086
  [ -f "$out" ] || "$PY" "$S/widen_checkpoint.py" "$PV21/t_r0vp_s$1/model_2343.pt" "$out.tmp" --add_person_mem $OBS \
    --set speed_cap_range=0.08,0.16 $SEES $MEM > /dev/null \
    && { [ -f "$out" ] || mv "$out.tmp" "$out"; } || return 1
  echo "$out"
}
ia_asks_for_memory() {  # the judge of this copy on the finished ia runs; document rl_band_imitation 5
  local ia=${IA_RUNS:-/d/isaac/runs/store_arena/im_1223/runs}
  "$PY" "$S/person_wait_judge.py" imit "$ia" "$PV21" "$ROOT/ia.json" "$ROOT/ia.md" ia > /dev/null || return 1
  "$PY" -c 'import json, sys; d = json.load(open(sys.argv[1])); sys.exit(not d["candidates"]["ia"]["unseen_inside"]["memory_next"])' "$ROOT/ia.json"
}
judge_imit() {  # run names -> json, md; exit 0 only when every run is there
  "$PY" "$S/person_wait_judge.py" imit "$R" "$PV21" "$R/$1.json" "$R/$1.md" "$1"
  case $? in 0) ;; 3) echo "$1 not judged yet: the other seed is missing" ;; *) echo "the judge failed"; return 1 ;; esac
}
cd /d/isaac/IsaacLab || exit 2
case "$STAGE" in
  smoke)
    train chk_r3a 3 256 20 r3a && train chk_r3b 3 256 20 r3b || exit 1
    # shellcheck disable=SC2086
    step chk_rule eval.json "$PY" "$S/play.py" --out "$R/chk_rule" --viz none --checkpoint "$PV21/t_r0vp_s1/model_2343.pt" \
      --num_envs 256 --episodes 1 --seed 7 $CELL_xcross $SEES --person_path_stop 0.65,0.12,0.5 || exit 1 ;;
  diag)
    for k in 1 2; do
      ck=$PV21/t_r0vp_s$k/model_2343.pt
      # shellcheck disable=SC2086
      play "e_vel0_s${k}_xcross" "$ck" $CELL_xcross $SEES --set person_vel_ablate=1 || exit 1
      # shellcheck disable=SC2086
      play "e_rule_s${k}_xcross" "$ck" $CELL_xcross $SEES --person_path_stop 0.65,0.12,0.5 || exit 1
    done
    # shellcheck disable=SC2086
    play e_same_s1_xcross "$PV21/t_r0vp_s1/model_2343.pt" $CELL_xcross $SEES || exit 1
    "$PY" "$S/person_wait_judge.py" diag "$R" "$PV21" "$R/diag.json" "$R/diag.md" ;;
  r3)
    FAIL=0
    for run in ${*:-r3a_s1 r3b_s1 r3a_s2 r3b_s2}; do
      case "$run" in r3[ab]_s[12]) ;; *) echo "unknown run $run"; exit 2 ;; esac
      train "t_$run" "${run##*_s}" 4096 300 "${run%%_*}" || { echo "t_$run failed; next run"; FAIL=1; continue; }
      evals "$run" || FAIL=1
    done
    "$PY" "$S/person_wait_judge.py" r3 "$R" "$PV21" "$R/r3.json" "$R/r3.md" || FAIL=1
    exit $FAIL ;;
  band_try)
    for rule in "true" vision; do
      # shellcheck disable=SC2086
      step "try_${rule}" eval.json "$PY" "$S/play.py" --out "$R/try_${rule}" --viz none --num_envs 1024 --episodes 1 --seed 11 \
        --checkpoint "$PV21/t_r0vp_s1/model_2343.pt" $CELL_xcross $SEES --person_band "$rule" || exit 1
    done ;;
  band)
    FAIL=0
    for run in ${*:-ruleT_s1 ruleT_s2 ruleN_s1 ruleN_s2}; do
      case "$run" in
        ruleT_s[12]) rule="true" ;;
        ruleN_s[12]) rule=vision ;;
        *) echo "unknown run $run"; exit 2 ;;
      esac
      evals "$run" "$PV21/t_r0vp_s${run##*_s}/model_2343.pt" "--person_band $rule" || FAIL=1
    done
    "$PY" "$S/person_wait_judge.py" r3 "$R" "$PV21" "$R/band.json" "$R/band.md" ruleT ruleN
    case $? in 0) ;; 3) echo "not judged yet: the other runs are missing" ;; *) echo "the judge failed"; FAIL=1 ;; esac
    exit $FAIL ;;
  teach)
    FAIL=0
    for k in 1 2; do
      evals "ruleR_s$k" "$PV21/t_r0vp_s$k/model_2343.pt" "--person_band true,$TEACHER" || FAIL=1
    done
    "$PY" "$S/person_wait_judge.py" imit "$R" "$PV21" "$R/teach.json" "$R/teach.md" ruleR || FAIL=1
    exit $FAIL ;;
  teach16)
    FAIL=0
    for k in 1 2; do
      evals "ruleW_s$k" "$PV21/t_r0vp_s$k/model_2343.pt" "--person_band true,$TEACHER $TRACK" || FAIL=1
    done
    judge_imit ruleW || FAIL=1
    "$PY" "$S/band_seen.py" "$R/seen.json" 0.8 "$R/e_ruleW_s1_xcross" "$R/e_ruleW_s2_xcross" || FAIL=1
    "$PY" -c 'import json, sys; d = json.load(open(sys.argv[1])); sys.exit(not (d["complete"] and d["candidates"]["ruleW"]["pass"]))' \
      "$R/ruleW.json" || { echo "the teacher ruleW has not passed"; FAIL=1; }
    [ $FAIL = 0 ] && echo "$SHA" > "$R/teach16_ok"
    exit $FAIL ;;
  imit16_smoke)
    [ "$(cat "$ROOT/runs/teach16_ok" 2> /dev/null)" = "$SHA" ] || { echo "the teacher ruleW has not passed with this copy"; exit 2; }
    imitate chk_ib 3 256 20 "$PV21/t_r0vp_s1/model_2343.pt" || exit 1
    # shellcheck disable=SC2086
    step chk_watch eval.json "$PY" "$S/play.py" --out "$R/chk_watch" --viz none --checkpoint "$R/chk_ib/model_2362.pt" \
      --num_envs 256 --episodes 1 --seed 11 $CELL_xcross $SEES --person_band "watch,$TEACHER" || exit 1
    "$PY" "$S/band_imitation.py" "$R/chk_ib/run.json" && touch "$R/ok" || exit 1 ;;
  imit16)
    [ "$(cat "$R/teach16_ok" 2> /dev/null)" = "$SHA" ] || { echo "the teacher ruleW has not passed with this copy"; exit 2; }
    [ -f "$ROOT/smoke16_${SHA:0:12}/ok" ] || { echo "run imit16_smoke from this copy first"; exit 2; }
    for run in ${*:-ib_s1 ib_s2}; do
      case "$run" in ib_s[12]) ;; *) echo "unknown run $run"; exit 2 ;; esac
      k=${run##*_s}
      imitate "t_$run" "$k" 4096 300 "$PV21/t_r0vp_s$k/model_2343.pt" || exit 1
      evals "$run" "$R/t_$run/model_2642.pt" "--person_band watch,$TEACHER $TRACK" || exit 1
      "$PY" "$S/band_seen.py" "$R/seen_$run.json" 0.8 "$R/e_${run}_xcross"  # a record, not a condition for the policy
    done
    judge_imit ib || exit 1 ;;
  imit_smoke)
    imitate chk_ia 3 256 20 "$PV21/t_r0vp_s1/model_2343.pt" || exit 1
    # shellcheck disable=SC2086
    step chk_watch eval.json "$PY" "$S/play.py" --out "$R/chk_watch" --viz none --checkpoint "$R/chk_ia/model_2362.pt" \
      --num_envs 256 --episodes 1 --seed 11 $CELL_xcross $SEES --person_band "watch,$TEACHER" || exit 1
    "$PY" "$S/band_imitation.py" "$R/chk_ia/run.json" && touch "$R/ok" || exit 1 ;;
  imit)
    "$PY" -c 'import json, sys; d = json.load(open(sys.argv[1])); sys.exit(not (d["complete"] and d["candidates"]["ruleR"]["pass"]))' \
      "$ROOT/teach/runs/teach.json" || { echo "the teacher ruleR has not passed"; exit 2; }
    [ -f "$ROOT/smoke_${SHA:0:12}/ok" ] || { echo "run imit_smoke from this copy first"; exit 2; }
    for run in ${*:-ia_s1 ia_s2}; do
      case "$run" in ia_s[12]) ;; *) echo "unknown run $run"; exit 2 ;; esac
      k=${run##*_s}
      imitate "t_$run" "$k" 4096 300 "$PV21/t_r0vp_s$k/model_2343.pt" || exit 1
      evals "$run" "$R/t_$run/model_2642.pt" "--person_band watch,$TEACHER" || exit 1
    done
    judge_imit ia || exit 1 ;;
  imit_ppo)
    grep -q '"ppo_next": true' "$R/ia.json" || { echo "ia.json does not ask for PPO"; exit 2; }
    for run in ${*:-iap_s1 iap_s2}; do
      case "$run" in iap_s[12]) ;; *) echo "unknown run $run"; exit 2 ;; esac
      k=${run##*_s}
      # shellcheck disable=SC2086,SC2046
      step "t_$run" "model_2941.pt" "$PY" "$S/train.py" --out "$R/t_$run" --viz none --num_envs 4096 --max_iterations 300 \
        --seed "$k" --init "$R/t_ia_s$k/model_2642.pt" --symmetry aug $BASE $(cand_sets r3b) || exit 1
      evals "$run" "$R/t_$run/model_2941.pt" "--person_band watch,$TEACHER" || exit 1
    done
    judge_imit iap || exit 1 ;;
  mem_try)
    ia_asks_for_memory || { echo "ia is not finished or does not ask for the memory step"; exit 2; }
    m=$(mem_start 1) || { echo "no start checkpoint"; exit 1; }
    old=$PV21/t_r0vp_s1/model_2343.pt last=model_2492.pt
    small() {  # tag, checkpoint, extra arguments: x_cross with 1024 envs, seed 11
      # shellcheck disable=SC2086
      step "e_$1_xcross" eval.json "$PY" "$S/play.py" --out "$R/e_$1_xcross" --viz none --checkpoint "$2" --num_envs 1024 \
        --episodes 1 --seed 11 $CELL_xcross $SEES --person_band "watch,$TEACHER" ${3:-}
    }
    imitate t_mem 3 1024 150 "$m" "$MEM" && small mem "$R/t_mem/$last" "$MEM" || exit 1
    imitate t_memH 3 1024 150 "$m" "$MEM --imitate_huber 0.05" && small memH "$R/t_memH/$last" "$MEM" || exit 1
    imitate t_H 3 1024 150 "$old" "--imitate_huber 0.05" && small H "$R/t_H/$last" || exit 1
    small r0vp "$old" || exit 1
    for t in t_mem t_memH t_H; do "$PY" "$S/band_imitation.py" "$R/$t/run.json" || { echo "$t: wiring"; exit 1; }; done
    "$PY" "$S/person_wait_judge.py" pick "$R" "$R/pick.json" ;;
  mem | mem_ppo)
    ia_asks_for_memory || { echo "ia is not finished or does not ask for the memory step"; exit 2; }
    HUBER=$("$PY" -c 'import json, sys; print(json.load(open(sys.argv[1]))["huber"])' "$ROOT/try_${SHA:0:12}/pick.json" 2> /dev/null | tr -d '\r')
    case "$HUBER" in 0 | 0.05) ;; *) echo "run mem_try from this copy first: it chooses the loss"; exit 2 ;; esac
    if [ "$STAGE" = mem ]; then
      for run in ${*:-im_s1 im_s2}; do
        case "$run" in im_s[12]) ;; *) echo "unknown run $run"; exit 2 ;; esac
        k=${run##*_s}; m=$(mem_start "$k") || { echo "no start checkpoint"; exit 1; }
        imitate "t_$run" "$k" 4096 300 "$m" "$MEM --imitate_huber $HUBER" || exit 1
        evals "$run" "$R/t_$run/model_2642.pt" "$MEM --person_band watch,$TEACHER" || exit 1
      done
      judge_imit im || exit 1
    else
      grep -q '"ppo_next": true' "$R/im.json" || { echo "im.json does not ask for PPO"; exit 2; }
      for run in ${*:-imp_s1 imp_s2}; do
        case "$run" in imp_s[12]) ;; *) echo "unknown run $run"; exit 2 ;; esac
        k=${run##*_s}
        # shellcheck disable=SC2086,SC2046
        step "t_$run" "model_2941.pt" "$PY" "$S/train.py" --out "$R/t_$run" --viz none --num_envs 4096 --max_iterations 300 \
          --seed "$k" --init "$R/t_im_s$k/model_2642.pt" --symmetry aug $BASE $MEM $(cand_sets r3b) || exit 1
        evals "$run" "$R/t_$run/model_2941.pt" "$MEM --person_band watch,$TEACHER" || exit 1
      done
      judge_imit imp || exit 1
    fi ;;
  more)
    [ $# -gt 0 ] || { echo "more needs run names"; exit 2; }
    for run in "$@"; do
      case "$run" in
        r3b600_s[12]) from=r3b_${run##*_} it=2343 ;;
        r3b900_s[12]) from=r3b600_${run##*_} it=2642 ;;
        *) echo "unknown run $run"; exit 2 ;;
      esac
      # the final model by name: an intermediate one would give fewer iterations than the name says
      ck=$R/t_$from/model_$it.pt new=$R/t_$run/model_$((it + 299)).pt
      [ -f "$R/t_$from/.done" ] && [ -f "$ck" ] || { echo "t_$run needs the finished t_$from with $ck"; exit 2; }
      # shellcheck disable=SC2086,SC2046
      step "t_$run" "model_$((it + 299)).pt" "$PY" "$S/train.py" --out "$R/t_$run" --viz none --num_envs 4096 --max_iterations 300 \
        --seed "${run##*_s}" --resume "$ck" --symmetry aug $BASE $(cand_sets r3b) || exit 1
      [ -f "$new" ] || { echo "$new is missing"; exit 1; }
      evals "$run" "$new" || exit 1
    done ;;
esac
