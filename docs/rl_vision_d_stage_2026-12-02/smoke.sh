#!/usr/bin/env bash
# D단계 스모크 (8판 전): 고정 사본 SRC 에서
#  1. 네 설정 (R0, R2, R0+V, R2+V) 을 64 env · 3번 학습 + 64 env x_cross 평가로 끝까지 돌린다 (queue.sh 그대로, 판마다 잠금).
#  2. 학습 장면 (demohistsym 학습 설정 + S+ 섞기 0.3) 을 64 env · 에피소드 10개씩 평가해 실제 S+ 비율을 잰다.
#     같은 일을 V 를 켠 정책으로 한 번 더 돌려 env 마다 첫 에피소드 초기 장면 해시가 같은지 본다.
# 사용: bash docs/rl_vision_d_stage_2026-12-02/smoke.sh <SRC> [결과 폴더]
set -u
SRC=$(cd "${1:?frozen source dir}" && pwd) || exit 2
OUT=${2:-/d/isaac/runs/store_arena/d12/smoke_$(date +%m%d_%H%M)}
HERE=$(cd "$(dirname "$0")" && pwd)
PY=${PY:-/d/isaac/IsaacLab/.venv/Scripts/python.exe}
LOCK=${LOCK:-/c/Users/pjw/ros2camp/.heavy_run.lock}
QDIR=${QDIR:-/c/Users/pjw/ros2camp/.heavy_run.queue}
QNAME=rl-d12-smoke
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
[ -e "$OUT" ] && { echo "$OUT exists: use a new folder"; exit 2; }
mkdir -p "$OUT"
SHA=$(cat "$SRC/SOURCE_SHA")
R=$OUT QNAME=$QNAME ITERS=3 NUM_ENVS=64 EVAL_ENVS=64 CELLS=xcross PAUSE_S=0 \
  bash "$SRC/docs/rl_vision_d_stage_2026-12-02/queue.sh" "$SRC" r0_s1 r2_s1 r0v_s1 r2v_s1 \
  || { echo "smoke queue failed"; exit 1; }

# ---- 2. S+ 비율과 V 켬/끔 초기 장면 해시 ----
OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4"
TRAIN_SCENE="$OBS --set speed_cap_range=0.08,0.16 --set robot_max=2 --set robot_priority_prob=0.5 \
--set handover_start_prob=0.15 --set obstacle_demo_share=0.5 --set mover_cross_prob=0.5 --set robot_cleaner_prob=0.5 \
--set mover_splus_prob=0.3"
until [ -z "$(ls -A "$QDIR" 2>/dev/null)" ] && mkdir "$LOCK" 2>/dev/null; do
  echo "splus: waiting (lock: $(cat "$LOCK/owner" 2>/dev/null)); retry in 30 s"
  sleep 30
done
echo "$QNAME splus $(date -Iseconds) (RL D단계 스모크)" > "$LOCK/owner"
release() { [ "$(cut -d' ' -f1-2 "$LOCK/owner" 2>/dev/null)" = "$QNAME splus" ] && rm -rf "$LOCK"; }
trap release EXIT
cd /d/isaac/IsaacLab || exit 1
P=$SRC/learning/store_arena
# shellcheck disable=SC2086
"$PY" "$P/play.py" --out "$OUT/splus_novis" --viz none --checkpoint /d/isaac/runs/store_arena/n26/t_demo_hist_sym/model_2044.pt \
  --num_envs 64 --episodes 10 --seed 7 $TRAIN_SCENE < /dev/null > "$OUT/splus_novis.log" 2>&1
rc1=$?
echo "splus_novis exit=$rc1"
# shellcheck disable=SC2086
"$PY" "$P/play.py" --out "$OUT/splus_vis" --viz none --checkpoint "$OUT/init_demohistsym_vision_${SHA:0:12}.pt" \
  --num_envs 64 --episodes 10 --seed 7 $TRAIN_SCENE --set vision_obs=1 --dump_obs 200 < /dev/null > "$OUT/splus_vis.log" 2>&1
rc2=$?
echo "splus_vis exit=$rc2"
"$PY" - "$OUT" <<'EOF'
import json, sys
import numpy as np
out = sys.argv[1]
def h(d):
    return np.load(f"{out}/{d}/episodes.npz")["env_scene_hash"]
res = {}
for a, b in (("e_r0_s1_xcross", "e_r0v_s1_xcross"), ("e_r2_s1_xcross", "e_r2v_s1_xcross"),
             ("e_r0_s1_xcross", "e_r2_s1_xcross"), ("splus_novis", "splus_vis")):
    try:
        res[f"{a} == {b}"] = bool(np.array_equal(h(a), h(b)))
    except Exception as e:  # noqa: BLE001
        res[f"{a} == {b}"] = f"error {e}"
for d in ("splus_novis", "splus_vis"):
    try:
        j = json.load(open(f"{out}/{d}/eval.json", encoding="utf-8"))
        res[d] = {"splus_rate": j.get("splus_rate"), "splus_counts": j.get("splus_counts"),
                  "episodes": j.get("episodes")}
    except Exception as e:  # noqa: BLE001
        res[d] = f"error {e}"
# V 가 실제로 채워지는지: 앞 200 스텝 관측의 마지막 8칸 (vision_has 비율, 칸별 평균)
try:
    o = np.load(f"{out}/splus_vis/obs_dump.npz")["obs"][..., -8:]
    res["vision_dump"] = {"has_frac": float((o[..., 0] > 0.5).mean()),
                          "col_mean": [round(float(x), 4) for x in o.reshape(-1, 8).mean(0)]}
    res["vision_seen"] = res["vision_dump"]["has_frac"] > 0
except Exception as e:  # noqa: BLE001
    res["vision_seen"] = f"error {e}"
json.dump(res, open(f"{out}/smoke_checks.json", "w", encoding="utf-8"), indent=1)
print(json.dumps(res, indent=1))
bad = [k for k, v in res.items() if v is not True and not (isinstance(v, dict) and None not in v.values())]
sys.exit(1 if bad else 0)
EOF
rc3=$?
[ $rc1 -eq 0 ] && [ $rc2 -eq 0 ] && [ $rc3 -eq 0 ] || { echo "smoke checks failed ($rc1 $rc2 $rc3)"; exit 1; }
echo "smoke ok"
