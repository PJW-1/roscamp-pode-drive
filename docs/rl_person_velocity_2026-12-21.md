# Person velocity observation (step 4 of the Isaac plan, 2026-12-21, fixed before any run)

Branch `feat/isaac-escape-s4` (on `feat/isaac-escape` = `integ/real-1218` 5a31cc2b9). Code only; nothing here has
been trained or evaluated yet.

## 1. What was brought from 12-02

`learning/` of `origin/feat/rl-vision-obs-2026-12-02` was copied as a whole (commit 0d420a0d3). Its `learning/`
equals the frozen source of the d12 runs (`D:/isaac/runs/store_arena/d12/src_ec42f7445619`, SOURCE_SHA
ec42f7445619...): `diff -rq` showed only `__pycache__` folders. `integ/real-1218` has no `learning/` commit since the
merge base 9070fb95e, so nothing in `learning/` was lost.

Not brought: the C++ plugin (`pode/pode_rl_controller`: vision_adapter, observation, policy_spec, fixtures) and
the widened policy folder. This tree is the real-robot tree. The one fixture the Python test reads
(`vision_cases.json`) is copied to `learning/goal_reach/fixtures/`; the test uses the plugin copy when it exists.

## 2. The three new cells

Switch: task key `person_vel_obs` (default 0; `make_spec` refuses it without `vision_obs=1`).
Block `person_vel`, right after `vision`, before the critic privileged items:

| index (127-wide actor obs of the demohistsym recipe) | name | value |
|---|---|---|
| 0-115 | demohistsym layout | unchanged |
| 116-123 | `vision_has` ... `vision_age` | 12-02 vision block V, unchanged |
| 124 | `person_vfwd` | person velocity along the robot heading / 0.2 m/s, clamped to [-1, 1] |
| 125 | `person_vleft` | person velocity to the robot's left / 0.2 m/s, clamped to [-1, 1] |
| 126 | `person_vvalid` | 1 when the estimate is valid; all three 0 otherwise |

Mirror (`--symmetry aug`): `person_vleft` and `vision_sin` change sign; every other vision and velocity cell is
kept.

The velocity is the person's own velocity over the floor (the robot's motion is removed), expressed in the
robot's heading now. 0.2 m/s: people in the scaled arena walk 0.05-0.15 m/s (`mover_spec`, S+ 0.05-0.12).

## 3. How the velocity is computed (not the simulator's true velocity)

`feat/agent-recovery` has no person velocity node (checked af0da8c31), so the rule is defined here and is
meant to be reused by the real node: `learning/store_arena/person_velocity.py` (plain Python, the reference)
and `person_velocity_torch.py` (vectorized, used by the env). `test_person_velocity.py` runs both on random
streams with gaps, outliers, resets and a moving, turning robot and finds the same numbers (max difference
below 1e-9) and the same validity on every step.

Input: the frames of the 12-02 vision noise model (`vision_sim.VisionModel`) that deliver a target whose
**observed** kind is `person`: capture time (with the 0.1-0.4 s latency), noisy distance and bearing, after
misses (5-30 %), misclassification (5-15 % person <-> cart) and the single-target choice. The tracker uses no
random numbers, so the vision and scene random streams are the same as in R0+V.

| step | rule | value |
|---|---|---|
| point | robot pose at the capture time + (distance, bearing) | env: true pose kept per step |
| association | joins if within `GATE_M + GATE_SPEED_MPS * dt` of the newest point | 0.15 m + 0.3 m/s |
| outlier | a far point is ignored while the track is fresh (newest point at most `MAX_AGE_S` old), else starts a new track | |
| window | points with stamp >= newest stamp - `WINDOW_S` | 1.0 s |
| estimate | least-squares slope of x(t), y(t) | |
| valid | >= `MIN_DETS` points, span >= `MIN_SPAN_S`, now - newest stamp <= `MAX_AGE_S` | 4, 0.4 s, 0.5 s |

Why these values: at 10-15 Hz with misses a 1 s window holds about 6-12 points, which brings the lateral noise
(2 deg bearing at 1 m = 3.5 cm) down to a few cm/s; shorter windows gave noise comparable to the people's speed.
0.5 s is the vision block's own expiry. The gate allows a person at twice the fastest arena speed plus the
position noise. Measured with the vision model (robot standing, person crossing, 512 envs, no Isaac):

| distance, speed | valid share | left mean | left std | forward std |
|---|---|---|---|---|
| 1.0 m, 0.10 m/s | 0.975 | 0.096 | 0.035 | 0.011 |
| 0.6 m, 0.05 m/s | 0.975 | 0.047 | 0.021 | 0.011 |
| 1.3 m, 0.15 m/s | 0.974 | 0.146 | 0.047 | 0.011 |

Assumptions the real node must match (or the training noise must be changed to the real values):

1. The detection stamp is the **capture** time (format doc 1, request N-1). Publish-time stamps shorten the age.
2. The robot pose at the capture time comes from TF (odom -> base_footprint) looked up at that stamp. The sim uses
   the true pose; odom drift over 1 s is assumed negligible.
3. Only detections classified `person` enter the track, from the same single-target topic as the vision block.
4. Distance and bearing are to the nearest surface point (format doc 1), bearing left +.
5. The real camera rate, latency, miss and confusion rates are inside the training ranges (10-15 Hz,
   0.1-0.4 s, 5-30 %, 5-15 %). These are still the 12-02 assumptions, not measurements.
6. Constants equal `person_velocity.py`; the exported `policy_spec.json` carries them under `person_vel`
   (`export_policy.PERSON_VEL_RULE`, checked by a test), so a C++ loader can refuse a mismatch.

C++ side later (not done): a `person_vel` block in `kBlockOrder` after `vision`, a port of
`person_velocity.py` fed by the vision adapter's person detections and TF at the stamp, spec checks like the
vision block's, and parity fixtures from `export_policy.obs_cases`.

## 4. Fairness against the d12 runs

The comparison reuses the 12-02 runs R0 (`d12/t_r0_s1`, `t_r0_s2`) and R0+V (`t_r0v_s1`, `t_r0v_s2`) and their
evaluations `d12/e_<run>_{xcross,demo1,aisle}`; they are not retrained.

- `learning/` differs from the d12 frozen source only by the switch, the new block and its tests (list in the
  commit message of this change). With `person_vel_obs=0` the env runs the same code path; the only line added
  to the shared vision path stores a flag (`VisionModel.last_det`) and draws nothing.
- **Outside `learning/` the tree is not the same**: `integ/real-1218` changed `fleet_map_v7.yaml` (nodes O, O_IN,
  O_X, O_OUT, Q1 and the q_step/work_in points moved, OUT_DOCK and HALL changed, docks now generated from
  `dock_markers`) and `fleet_core.fleet_map`, which the Isaac arena loads. Four learning tests already fail on
  5a31cc2b9 for this reason (test_cleaner_spec lap, test_demo_layout share zero, test_ghost_spec tee, test_mover_spec
  cart legs) and pass on the d12 source. Training on this tree would put the robot in a different arena from
  d12. So `freeze.sh` builds the frozen copy from the **d12 base commit** ec42f744 for everything and replaces only
  `learning/` with this branch's. `BASE_SHA` and `SOURCE_SHA` in the copy record both.
- Same start (demohistsym `model_2044.pt`, widened by `--add_vision` with `person_vel_obs=1`: 11 new inputs with
  zero first-layer weights, normalizer mean 0 / variance 1), same R0 reward, 300 iterations, 4096 envs,
  `--init_std 0.3`, `--symmetry aug`, seeds 1 and 2, same demohistsym `--set` list plus `mover_splus_prob=0.3` and
  `vision_obs=1`, same evaluation cells and seed 7. The only extra key is `person_vel_obs=1`.
- Not checked here: Isaac Lab / Isaac Sim / rsl_rl versions in `D:/isaac/IsaacLab/.venv` since 12-02. Compare
  `run_config.json` of a new run with `d12/t_r0v_s1/run_config.json` before trusting paired SEs; the judge
  reports whether each comparison was paired (same env set and first-episode scene hashes).

## 5. Pass rule (fixed before the runs)

Implementation `learning/store_arena/person_vel_judge.py` (reuses `d_stage_judge.load/compare/rate/met`).
For each control C in {R0, R0+V} and each training seed k in {1, 2}, with Delta_k = X_k - C_k and
T_k = max(2 SE_k, S_C), S_C = |C_1 - C_2| (same metric, same cell):

1. x_cross person collision rate (collision with a mover nearest at the collision; d12 definition): Delta_k < -T_k.
2. demo1 and aisle success rate: Delta_k > -T_k.

All 12 rows (2 controls x 3 rows x 2 seeds) must hold. Strict inequalities as in d12 (Delta = 0 with T = 0 fails
and is noted). Timeouts and w sign flips are printed for reference and do not decide (the user's rule names only
collisions and success).

Control values read from the d12 `episodes.npz` (seed 1, seed 2, S):

| control | x_cross person collision | demo1 success | aisle success |
|---|---|---|---|
| R0 | 46.36, 33.08 %, S 13.28 %p | 60.40, 60.23 %, S 0.17 | 82.18, 81.59 %, S 0.59 |
| R0+V | 39.33, 39.48 %, S 0.15 %p | 60.60, 60.86 %, S 0.27 | 81.86, 82.84 %, S 0.98 |

So passing needs, on both seeds, more than 13.28 %p fewer person collisions than R0 of the same seed (below
33.1 % on seed 1 and below 19.8 % on seed 2), and fewer than R0+V by more than 2 SE.

## 6. Commands (not run)

```bash
# from the repo (any worktree on this branch); writes /d/isaac/runs/store_arena/pv21/src_<sha12>
bash docs/rl_person_velocity_2026-12-21/freeze.sh <commit>
# GPU lock is held by the wrapper, the queue takes none
bash learning/gpu_run.sh "<owner>" bash docs/rl_person_velocity_2026-12-21/queue.sh /d/isaac/runs/store_arena/pv21/src_<sha12>
# judge again by hand
python learning/store_arena/person_vel_judge.py /d/isaac/runs/store_arena/pv21 /d/isaac/runs/store_arena/d12 out.json out.md
```

The widen step the queue runs (Isaac venv python, CPU only):

```
widen_checkpoint.py D:/isaac/runs/store_arena/n26/t_demo_hist_sym/model_2044.pt <R>/init_demohistsym_vision_pvel_<sha12>.pt \
  --add_vision --set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 \
  --set lidar_stride_steps=4 --set speed_cap_range=0.08,0.16 --set vision_obs=1 --set person_vel_obs=1
```

Smoke first (small): `NUM_ENVS=64 EVAL_ENVS=64 ITERS=3 R=/d/isaac/runs/store_arena/pv21_smoke queue.sh <SRC> r0vp_s1`.
Budget from d12: about 40 min training + 11 min evaluation per run, two runs.
