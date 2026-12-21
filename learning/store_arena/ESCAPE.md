# Stuck starts and escape fine-tune (step 3)

Code only; nothing here has been run in Isaac yet. Everything is off by default
(`stuck_start_prob=0`, all escape weights 0): an existing training or evaluation command builds no
stuck table, draws no extra random numbers and gets the same reward and logs as before.

| file | what it does |
|---|---|
| `stuck_spec.py` | no simulator: the Nav2 keepout mask, the stuck start table (pose, route, attach index, kind, train/held-out) |
| `escape_env.py` | `StuckStartMixin` of `StoreArenaEnv`: draws stuck starts, tracks escape, adds the reward candidates |
| `escape_reward.py` | escape test, potential, reward candidate terms, the per-kind summary in `eval.json` |
| `rule_backoff.py` | the rule baseline (`play.py --policy rule_backoff`) |
| `test_escape.py` | tests without Isaac |

## 1. Stuck start poses

The table is built once when the env is created (about 10 s for the 4416 routes of the
t_demo_hist_sym settings). Each row is a base_link pose (x, y, yaw), one of the precomputed routes
(`route_spec`), the path index the robot is attached to (`prog`), the kind and the split. For keepout poses the checks use the path index the env's first
`route_spec.follow` will move to (the nearest point within `follow_window` of the attach index). The
route's boxes are placed as usual, the episode's progress starts at the attach index, so the policy
sees the lookahead point `lookahead_m` ahead on that route as its goal, and success is still
reaching the route's goal node.

| kind | pose |
|---|---|
| `shelf` | beside one of the three shelves (the charging dividers are inside `keepout_extra` and are excluded): a route point within `stuck_path_m` 0.30 m of the shelf picks the face, the robot sits beside it (+-0.15 m along the face) with footprint clearance U(0.01, 0.03) m, heading half the time into the face (+-0.6 rad) and half along it (+-0.3 rad). Boxes must stay at least `escape_clear_m` away (otherwise it is a box pose). |
| `box` | beside one of the route's static boxes (layouts 1..95, the same boxes the episode places), same clearance and headings; the box itself must set the clearance (box clearance <= 0.03 m), so a box next to a shelf or a narrow gap is included, like the 2026-12-18 Gazebo case of a carrier at (0.54, 0.24) beside a box. |
| `keepout` | centre on a HALL cell that the real Nav2 keepout mask closes, random yaw, clearance >= 0.01 m. The mask is `fleet_core.fleet_map.keepout.mask` at 1 cm (the same function the Gazebo and real maps use): `keepout_extra` [0.19, 0, 0.31, 0.20] and [0.45, 0, 0.57, 0.20] plus the non-shared zones (WORK_DOCK, J_E, EXPRESS, OUT_DOCK) grown by 0.06 m, minus the WORK dock opening. The lidar does not see it, so the attach point, its lookahead point and the route's goal node are all outside the mask. |

Common checks: footprint (`footprint_x`, `footprint_y`, the env's collision box) clearance to walls,
shelves and the route's boxes >= 0.01 m (`graze_m` is 0.005, so no start is a collision), shelf and
box poses are outside the keepout mask, the attach point is within 0.30 m and leaves at least
`stuck_min_remaining_m` 0.5 m of path.

Counts with the t_demo_hist_sym route settings (`obstacle_demo_share=0.5`, 96 layouts, seed 0,
2048 candidates per kind before the split and the guard):

| kind | train | held-out | held-out area |
|---|---|---|---|
| shelf | 947 | 219 | 7 cells of 10 cm, x 0.62..1.57 |
| box | 1163 | 221 | 27 cells, x 0.26..1.77 |
| keepout | 1245 | 341 | 5 cells: WORK_DOCK pad (186), J_E/EXPRESS pad (129), OUT_DOCK pad (26) |

Training keepout poses: OUT_DOCK pad (520), east `keepout_extra` (254), WORK_DOCK pad (207),
J_E/EXPRESS pad (148), west `keepout_extra` (116). Neither charging-divider rect is in the held-out set.

**Hold-out.** The floor is cut into 10 cm cells (`stuck_cell_m`), one split for all kinds. Cells are
visited in a seeded hash order and taken into the held-out set when they hold a pose of a kind whose
held-out share is still below 25 %, until every kind reaches 25 % (a kind can end above it); then
every pose within `stuck_guard_m` 0.02 m of a cell of the other set is dropped. So no held-out start
of any kind is in a cell a training start uses, and every training start is at least 2 cm (in
practice mostly much more) from every held-out start. The table does not depend on `stuck_kinds`
(each kind has its own random stream, a kind with no candidates, e.g. box with `obstacle_max=0`, is
empty). Why cells and not a plain seeded hash per pose: a
per-pose split puts near-copies of each held-out pose (a millimetre away, same face, same heading)
into training, which measures memory, not escaping. Why not one whole region per kind: with three
shelves and a few keepout patches a region split leaves too few places per set. The cost: held-out
places are not a random sample of the arena (for keepout it is the east charging divider and two
pads, while training has the west divider and the WORK pad); compare the policies on the same rows
(`episodes.npz` `stuck_row`), and read the per-kind rows separately.

The table depends on the layout yaml, the route fields (`route_seed`, `obstacle_*`,
`excluded_node_kinds`, ...) and the `stuck_*` fields. Training and evaluation must use the same route
`--set`s (in particular `obstacle_demo_share=0.5`); `eval.json` records the table digest
(`stuck_table`) so two evaluations can be checked to have used the same poses.

## 2. Escape metric (in `play.py`)

An episode **escapes** at the first step where both hold: footprint clearance to walls, shelves
and the route's boxes >= `escape_clear_m` 0.05 m, and the base_link centre is outside the keepout
mask; no collision before (a collision ends the episode). `eval.json` `by_stuck_kind` reports per
kind and for all stuck starts:

- `escape_rate`: escaped within `escape_s` 10 s,
- `success`, `collision`, `oob`, `timeout`: the usual episode outcomes (goal node reached etc.),
- `collision_before_escape`: collided without having escaped,
- `escape_s_mean`, `escape_s_p90` (escaped episodes), `unique_poses`.

Values: 0.05 m is above the start range (0.01..0.03 m), equals the Nav2 local costmap
`cost_scaling_dist` 0.05 m used for MPPI/RPP, and is reachable in both aisles (0.35 and 0.37 m wide
for a 0.094 m body). 10 s is Nav2's `movement_time_allowance` (the progress checker aborts a
controller that has not moved for 10 s); the real case froze for about 8 s. The centre test for the
keepout is the same cell test the real planner uses (a start inside a closed cell has no plan).
Per-pose escape times are in `episodes.npz` (`stuck_escape_s`, `inf` if never) for other cut-offs.

The pass criteria are written by the main session before any run.

## 3. Reward candidates (all off by default)

The existing reward (task_spec `compute_reward` + store arena terms) per step: progress
`(d_prev - d_now) / (v_cap dt)` on the remaining path length, time -0.05, arrival +10, collision -10,
near wall -0.2 at 0 m to 0 at 0.08 m, action rate, w flips. The candidates only change stuck
episodes, and only until the robot has escaped.

| | settings | formula (per step, stuck episode, before the escape step inclusive) |
|---|---|---|
| E0 | `stuck_start_prob=0.5` only | existing reward |
| E1 | E0 + `w_escape_shaping=5` (`escape_depth_m=0.10`) | `w (phi_t - phi_{t-1})`, `phi_0` from the start pose, `phi = min(min(clear / 0.05, 1), 1 - min(depth / 0.10, 1))`, depth = distance from the centre to the nearest open cell of the keepout mask; `phi = 1` once escaped and the term stops |
| E2 | E0 + `w_escape_bonus=3` + `escape_free_back=1` | `+3` once at the escape step; while not escaped, a negative progress term is refunded: `+max(-progress, 0)` |

Expected behaviour and risks:

- **E0.** Learns from stuck starts with the existing signal: the near-wall penalty already pushes
  away from the shelf, but the only way out is often a reverse or a turn that first lengthens the
  remaining path, which progress punishes (-0.42 per step at -0.05 m/s with the 0.12 cap). Expect it to
  learn turning-out escapes and still avoid reversing; risk: timeouts and dithering in the tight
  poses, as the base policy does now. It is also the control for E1 and E2.
- **E1.** Dense, potential-based guidance toward clearance and out of the keepout. The sum over an
  episode telescopes to `w (phi_escape - phi_0)`, at most `w (1 - phi_0)` (about +3 to +4 for a
  0.01..0.03 m start), so oscillating near the obstacle earns nothing net and the term cannot be
  farmed. Expect quicker, more direct escapes. Risks: the potential is about static geometry only, so
  it can reward backing toward a mover in `stuck_dynamic=1` runs; the clearance part may bias toward
  the side with more room rather than toward the goal (the progress term still pulls to the path);
  with gamma 0.99 the shaping is not exactly policy-invariant (small, as the episode horizon of the
  term is a few seconds).
- **E2.** Sparse bonus plus permission to reverse while stuck. Expect more reversing out of
  face-on poses (the behaviour the rule baseline hard-codes) and more decisive escapes. Risks: the
  refund lets the robot back up more than needed before it counts as escaped (bounded: once clearance
  reaches 0.05 m the refund stops, and the distance has to be driven again for progress); the bonus is
  one step and can be hard to discover from a converged policy, so it may learn slower than E1; if
  some pose is clear from the start in a way the metric already counts, the bonus is free (none in
  the table: all starts are below 0.05 m clearance or inside the mask). Learning to reverse
  everywhere: the refund applies only in stuck episodes before escape; normal episodes keep the
  progress penalty, so reversing in ordinary driving is still punished.

## 4. Rule baseline (`play.py --policy rule_backoff`)

`rule_backoff.py`, per env:
1. Back straight at 0.05 m/s (`backup_speed_mps` 0.08 of pode_fsm is above the policy's `v_min`
   -0.05, so both use the same limit) until 0.15 m (`backup_max_m`), 5 s (`backup_time_allowance_s`)
   or until the lidar sees something in the straight-back band (body width + 1 cm) nearer than
   `min(distance left, 0.05 m/s x 2.0 s)` (behavior_server `simulate_ahead_time` 2.0).
2. Turn in place toward the lookahead point, `w = sign(a) clamp(2|a|, 0.4, 1.0)` (behavior_server
   `min/max_rotational_vel`), until |a| < 0.15 rad.
3. Drive to it: `v = v_cap max(cos a, 0)`, `w = clamp(2a, +-1)`; back to step 2 if |a| > 0.6 rad.

It goes through the same action pipeline (action -> target with `v_cap` -> rate limit -> wheels),
runs on the same held-out rows (`stuck_eval=1` makes env i's k-th episode row `(i + k num_envs) mod
rows`, the same for every policy) and is scored by the same metric.

## 5. Settings (`--set`, ArenaSpec)

| field | default | meaning |
|---|---|---|
| `stuck_start_prob` | 0 | share of episodes that start stuck (0 = off) |
| `stuck_kinds` | `shelf,box,keepout` | kinds to draw |
| `stuck_set` | `train` | `heldout` for evaluation |
| `stuck_eval` | 0 | 1 = deterministic rows by env id (evaluation) |
| `stuck_dynamic` | 0 | 0 = no person, cart or fleet robot in stuck episodes |
| `stuck_clear_m` | 0.01,0.03 | start clearance of shelf and box poses |
| `stuck_candidates`, `stuck_seed`, `stuck_holdout_frac`, `stuck_cell_m`, `stuck_guard_m`, `stuck_path_m`, `stuck_min_remaining_m` | 2048, 0, 0.25, 0.10, 0.02, 0.30, 0.5 | table |
| `escape_clear_m`, `escape_s` | 0.05, 10 | escape metric |
| `w_escape_shaping`, `escape_depth_m` | 0, 0.10 | E1 |
| `w_escape_bonus`, `escape_free_back` | 0, 0 | E2 |

Stuck starts do not mix with `robot_scenario` or `ghost_pairs` (the env refuses). They replace the
corner and handover start of the same episode.

## 6. Commands (Git Bash; wrap GPU commands with `learning/gpu_run.sh`)

```bash
cd /d/isaac/IsaacLab
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
S=<this worktree>/learning/store_arena
P=D:/isaac/runs/store_arena/n26/t_demo_hist_sym/model_2044.pt
# the 16 --set of n26/t_demo_hist_sym/run_config.json (observation layout 116 unchanged)
BASE="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set speed_cap_range=0.08,0.16 \
 --set w_action_rate=-0.05 --set w_w_flip=-0.5 --set robot_max=2 --set robot_priority_prob=0.5 \
 --set handover_start_prob=0.15 --set near_wall_m=0.08 --set w_near_wall=-0.2 --set obstacle_demo_share=0.5 \
 --set mover_cross_prob=0.5 --set robot_cleaner_prob=0.5 --set lidar_frames=3 --set lidar_stride_steps=4"
E1="--set w_escape_shaping=5"                                # E0: nothing; E2: --set w_escape_bonus=3 --set escape_free_back=1

# small check (new folder; never the n26 folder)
bash learning/gpu_run.sh "<owner>" .venv/Scripts/python.exe $S/train.py --out D:/isaac/runs/store_arena/esc/chk_E1 \
  --viz none --num_envs 256 --max_iterations 20 --seed 3 --init $P --init_std 0.3 --symmetry aug \
  $BASE --set stuck_start_prob=0.5 $E1
# full run
bash learning/gpu_run.sh "<owner>" .venv/Scripts/python.exe $S/train.py --out D:/isaac/runs/store_arena/esc/t_esc_E1 \
  --viz none --num_envs 4096 --max_iterations 300 --seed 3 --init $P --init_std 0.3 --symmetry aug \
  $BASE --set stuck_start_prob=0.5 $E1

# held-out evaluation: 781 rows (219 + 221 + 341), one episode each; same for every policy
EVAL="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 \
 --set lidar_stride_steps=4 --set obstacle_demo_share=0.5 --set robot_max=2 --set robot_priority_prob=0.5 \
 --set speed_cap_range=0.12,0.12 --set stuck_start_prob=1 --set stuck_set=heldout --set stuck_eval=1"
bash learning/gpu_run.sh "<owner>" .venv/Scripts/python.exe $S/play.py --checkpoint <model.pt> --num_envs 781 \
  --episodes 1 --seed 7 --viz none --out D:/isaac/runs/store_arena/esc/e_<name>_held $EVAL
# rule baseline: add --policy rule_backoff (the checkpoint is loaded but not used)
```

Check the printed `[ARENA] stuck starts ...` line: the held-out count must equal `--num_envs` (each row
once); if the routes change, the count changes. Also run the usual rand/aisle/demo1/demo2/head cells
with the stuck settings off to see that normal driving did not get worse.

Not verified: none of this has run in Isaac; the env hooks (`_stuck_*` calls in
`store_arena_env.py`) are checked only by tests with a fake env and by the play.py syntax.
