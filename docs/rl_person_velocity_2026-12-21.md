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

The velocity uses the real person-tracking node's method: branch `feat/agent-recovery-person-tracks` at
ce0122630, `pode/pode_vision/pode_vision/tracks.py` (`CVKalman`, `TrackParams`, the `valid` of
`Tracker.snapshot`) and `track_node.py` (which detections feed a track, "now", "alive"). The tracker was
ported from `pinky_dynamic_v424.py`. `learning/store_arena/person_velocity.py` is the port (numpy, no ROS).
`person_velocity_torch.py` is its vectorized twin for the env: a batched 4x4 Kalman filter in float64.
An exact copy of the real `tracks.py` is kept as `learning/store_arena/fixtures/real_tracks_ce0122630.py`, and
`test_person_velocity.py` checks three things:
- On four hand streams (walk, noisy with gaps, outlier, long gap), the port gives the real `CVKalman`'s status
  word, state and covariance (to 1e-12) and its validity at four "now" values.
- Port and twin agree on random streams with gaps, silences, outliers (gate rejections), resets and a
  moving, turning robot: same validity on every step, numbers within 1e-9.
- The tracker draws no random numbers, so the vision and scene random streams are the same as in R0+V.

Real rule, as ported:

| part | rule | value |
|---|---|---|
| filter | constant velocity, state (x, y, vx, vy) in odom, Joseph-form update | meas std 0.05 m, accel std 0.15 m/s^2, initial velocity std 0.20 m/s |
| point | robot pose at the detection's stamp + (distance, bearing) | env: true pose kept per step |
| gate | Mahalanobis^2 of the detection to the prediction <= 9.21, else REJECT (track unchanged) | 9.21 |
| reset | a track not updated for more than 0.5 s is dropped (at each update by the frame stamp, at each snapshot by now); the next detection starts a new one | reset_gap 0.5 s |
| valid | samples >= 5, last - first update >= 0.3 s, 0 <= age <= 0.5 s, and alive | |
| age | now - last update stamp; now = newest frame's scan stamp + its scan-to-receive lag (0 if outside -0.05..2.0 s: clocks out of sync) + (node clock - receive time) = the node clock when clocks agree, so the age includes the latency | |
| alive | last detection message (even an empty one) received <= 0.5 s ago on the node clock, not camera/scan lost | |
| output | (vx, vy) of the state, rotated into the robot heading now, / 0.2 m/s, clamped; zeros when not valid | |

What feeds the track in the sim:
- Frames of the 12-02 vision model (`vision_sim.VisionModel`) whose target is observed as kind `person`.
  The real node also matches tracks only within one kind.
- These frames carry the 0.1-0.4 s latency, 5-30 % misses, 5-15 % person <-> cart confusion, noise and the
  single-target choice.
- "alive" counts every frame that arrived and was not missed (`VisionModel.last_got`), including frames
  with no target. An empty message plays that part in the real node.

Deliberate differences from the real node:

1. **One track per robot.** The sim vision model holds one target per frame (format doc 1). The real
   detector sends every lidar cluster within 1.0 m and +-31 deg, and the real `Tracker` keeps a track per
   object and kind; since ce0122630 it pairs by Hungarian assignment (first the most gated pairs, then the
   smallest total Mahalanobis cost), which for one detection per kind is the same as plain gating. A
   detection outside every gate starts a NEW track in the
   real node. Here it is rejected (`CVKalman.update` "REJECT") and dropped.
   - If the held target jumps to another person outside the gate, the sim keeps giving the old person's
     velocity, still valid, until it ages out (0.5 s). The real node then has a new, not yet valid track for
     the new person beside the old one. The outputs differ in that window, depending on which track a
     consumer picks.
   - Which person track an RL node would pick from the real multi-track list is not defined by the real node.
     The sim's choice is "the target the vision model holds", the nearest visible object with 0.07 m
     hysteresis.
2. **Step-quantized time.** Times are whole 20 Hz control steps converted to seconds. Duration comparisons
   (reset gap, minimum duration, age) carry a 1e-6 s tolerance so that 10 steps count as 0.5 s and 6 steps as
   0.3 s. The real node compares float stamps without tolerance, so the two can differ only at an exact
   boundary.
3. **Age.** Since ce0122630 (after 8653d78b4) the real node's "now" adds the scan-to-receive lag back.
   With synced clocks (lag >= 0) it equals the node clock, so the age includes the vision latency. A lag
   outside -0.05..2.0 s (clocks out of sync, counted as `clock_off`) is set to 0, and a lag in -0.05..0 is
   clamped to 0 as well. The
   earlier dad2eb5b7 rule counted from receipt. The sim's clocks are synced, so the env passes the current
   episode step as "now". With latency 0.1-0.4 s and max age 0.5 s, a detection can be used for only
   0.1-0.4 s after it arrives; the table below shows the effect.
4. **TF and map frame.** The sim uses the true robot pose (odom = world). The real node rotates its output
   into map with the latest map <- odom TF and marks everything invalid without that TF. The sim always has
   it.
5. **Empty batches** (fix dad2eb5b7, kept in ce0122630): an empty message has no scan stamp and never touches a track, in both.
6. **Range.** The sim vision model sees 0.15-1.5 m (12-02 assumption). The real detector, in its default
   setting, sees only up to 1.0 m within +-31 deg. A person seen at 1.0-1.5 m has a valid velocity in the sim
   but no track in the real node.
7. **Rate and rounding.** The sim updates the cells every 20 Hz control step with unrounded filter values.
   The real `vision/tracks` is published at 10 Hz (`rate_hz`) with x, y, velocity and age rounded to 3
   decimals. A consumer of the real topic sees values and validity changes up to 0.1 s later.

Measured with the vision model (robot standing at the origin, person, radius 0.04, crossing ahead to the
left, 512 envs, from step 30 on, no Isaac; `test_person_velocity.through_vision`; age rule of ce0122630):

| distance, speed | latency | valid share | left mean | left std | forward mean | forward std |
|---|---|---|---|---|---|---|
| 1.0 m, 0.10 m/s | 0.1-0.4 s per env | 0.882 | 0.0937 | 0.0241 | -0.0001 | 0.0074 |
| 0.6 m, 0.05 m/s | 0.1-0.4 s per env | 0.880 | 0.0456 | 0.0138 | -0.0001 | 0.0070 |
| 1.3 m, 0.15 m/s | 0.1-0.4 s per env | 0.881 | 0.1417 | 0.0322 | -0.0001 | 0.0078 |
| 1.0 m, 0.10 m/s | 0.4 s (8 steps) all envs | 0.547 | 0.0848 | 0.0427 | 0.0002 | 0.0123 |
| 1.0 m, 0.10 m/s | 0.1 s (2 steps) all envs | 0.988 | 0.0956 | 0.0182 | 0.0000 | 0.0058 |

Why the valid share drops with latency:
- The age now includes the latency, and the snapshot drops a track that has gone more than 0.5 s by "now"
  without an update. At 0.4 s latency that leaves 0.1 s.
- So any gap of more than 0.1 s (2 control steps) between two person detections drops the track. That
  covers most misses, and frames where the person was classified as a cart. The next detection
  starts a new one, which needs 5 samples over 0.3 s before it is valid.
- A restarted filter also has less history, so the estimates are noisier and lower (left mean 0.085 at
  0.4 s latency).

The numbers before the snapshot prune was ported (commit d307f5fa8, same age rule): valid 0.972 for the
first three cases and 0.895 at 0.4 s latency. With the dad2eb5b7 rule (age without latency): 0.996.

Assumptions the real side must match, or the training noise must be changed to real values:
1. The detection stamp is the scan or capture time (the real detector stamps each detection with its scan
   time since 2026-12-21).
2. The robot pose at that stamp comes from TF (odom -> base_footprint). The sim uses the true pose. Odom
   drift over 0.5 s is assumed negligible.
3. The consumer picks one person track. Here it is the one fed by the single held target.
4. Distance and bearing are to the nearest surface point, bearing left +.
5. Real camera/scan rate, latency, miss and confusion rates fall inside the training ranges (10-15 Hz,
   0.1-0.4 s, 5-30 %, 5-15 %). These are still the 12-02 assumptions, not measurements. The real detector
   runs at 10 Hz.
6. The constants equal `TrackParams` at ce0122630 (a test checks this against the fixture copy). The
   exported `policy_spec.json` carries them under `person_vel` (`export_policy.PERSON_VEL_RULE`).

C++ / ROS side later (not done):
- a `person_vel` block in `kBlockOrder` after `vision`, fed from the real `vision/tracks` (pick the person
  track, rotate its map velocity into the robot heading, use its `valid`);
- spec checks against `PERSON_VEL_RULE`;
- parity fixtures from `export_policy.obs_cases`.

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
