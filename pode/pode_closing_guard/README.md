# pode_closing_guard

Nav2 controller shim that brings the RL controller's "stop when something comes closer" rule
(`pode_rl_controller/closing_guard.cpp`) to the plain controllers (RPP, MPPI chain). Lidar only.
Off by default: nothing changes unless a launch wraps a controller with it.

- `pode_closing_guard::ClosingGuardShim` (nav2_core::Controller) wraps another controller under the
  same name. While the guard holds it zeroes only forward speed; rotation and reverse pass through.
  Docking (`pode_dock`) does not go through the controller server and is never blocked.
  - `closing_guard_mode: stop` stops and goes on when the approach ends.
  - `closing_guard_mode: dodge` also steps away when the robot has stood for
    `closing_dodge_after_s` and the thing keeps coming: it checks five moves (straight back, back
    left or right on an arc, turn and step left or right) against lidar points (and the local costmap),
    drops any that pass too close to something or end facing a wall or another object, picks the one
    that leaves the approach line furthest, and stands if none is free. After the move it waits until
    nothing has come closer for `closing_dodge_clear_s`, then hands back to the inner controller,
    which goes on to the same goal.
- `pode_closing_guard::GuardProgressChecker` (nav2_core::ProgressChecker) wraps the real progress
  checker and reports progress while the shim stops or dodges (plus `closing_guard_grace_s`), up to
  `closing_guard_excuse_s` for one continuous stop.
- The shim publishes `closing_guard/state` (`stop`, `dodge`, `wait`, `idle`) so pode_fsm can pause its
  own stall timers.

Logs (WARN, the robot launch level): `CLOSING_STOP`, `CLOSING_GO`, `CLOSING_DODGE`,
`CLOSING_DODGE_DONE`, `CLOSING_DODGE_ABORT`, `CLOSING_NO_ROOM`, `CLOSING_PROGRESS_CAP`, and a
summary every `closing_summary_s`.

Limits: an approach slower than `closing_mps` (0.08 m/s) is not caught; the guard does not tell a
person from a robot; a dodge never goes more than `closing_dodge_max_total_m` in one stop.

Design, parameters and the pre-run test bars: `results/2026-12-23/closing_guard/README.md`.

Tests: `test_closing_guard` (same cases as the RL copy, `test/fixtures/closing/closing_cases.json`),
`test_dodge` (dodge planning), `test_closing_guard_shim` (shim and progress checker with a fake inner
controller in a simulated corridor).
