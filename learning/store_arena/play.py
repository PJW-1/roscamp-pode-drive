"""학습한 매장 아레나 정책을 평가한다 (결정적, headless).

모든 env 가 --episodes 개를 끝낼 때까지 돌려 결과를 세고 박스 수, mover 접근 거리별로도 나눈다.
앞쪽 --track 개 env 의 궤적은 rollouts.npz 로 저장한다 (plot_arena.py traj / anim).
"""

import argparse
import dataclasses
import hashlib
import json
import os
import sys
import time

import warp as wp

wp.config.enable_backward = False

from isaaclab.app import add_launcher_args, launch_simulation  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--checkpoint", type=str, required=True)
parser.add_argument("--out", type=str, required=True)
parser.add_argument("--num_envs", type=int, default=1024)
parser.add_argument("--episodes", type=int, default=4, help="Episodes counted per env.")
parser.add_argument("--track", type=int, default=16, help="Envs whose trajectories are saved.")
parser.add_argument("--seed", type=int, default=7)
parser.add_argument("--set", action="append", default=[], metavar="FIELD=VALUE")
parser.add_argument(
    "--still",
    action="store_true",
    help="command (v, w) = (0, 0) for the whole episode instead of the policy (unavoidable "
    "collisions; with the same seed and --episodes 1 every env's episode is the policy run's)",
)
parser.add_argument(
    "--capped",
    action="store_true",
    help="a policy trained without speed_cap_obs under --set speed_cap_range=c,c: its v target "
    "at the trained top speed, clamped to c (what the plugin does with a format-2 policy)",
)
parser.add_argument(
    "--front_stop",
    type=str,
    default="",
    metavar="RANGE_M,HALF_DEG",
    help="front stop on top of the policy: while any lidar ray within +-HALF_DEG of straight "
    "ahead is nearer than RANGE_M (from the lidar centre), a forward v target becomes 0 and w is "
    "kept (the front twin of the plugin's rear_stop_range; evaluation only)",
)
parser.add_argument(
    "--closing_stop",
    type=str,
    default="",
    metavar="RANGE_M,HALF_DEG",
    help="closing stop on top of the policy: a forward v target becomes 0 while a lidar ray within "
    "+-HALF_DEG of straight ahead is nearer than RANGE_M and gets nearer faster than the robot's "
    "own motion explains (lidar and own pose only; task_spec.ClosingGuard; evaluation only)",
)
parser.add_argument(
    "--closing_tune",
    type=str,
    default="",
    metavar="NAME=VALUE,...",
    help="fixed values of --closing_stop to change: lookback_s, spread_deg, closing_mps, hold_s, "
    "noise_m (std of range noise added to the scans the stop sees), min_rays (neighbouring rays "
    "that must trigger together)",
)
parser.add_argument(
    "--person_stop",
    type=str,
    default="",
    metavar="RANGE_M,HALF_DEG",
    help="person stop on top of the policy: a forward v target becomes 0 while a moving mover's "
    "centre is within RANGE_M of the robot centre and +-HALF_DEG of straight ahead (uses the "
    "simulator's mover state, which a real robot does not have: an upper bound; evaluation only)",
)
parser.add_argument(
    "--person_path_stop",
    type=str,
    default="",
    metavar="RANGE_M,SIDE_M,CLEAR_S[,WAIT_S]",
    help="stop-and-wait rule of the real robot on top of the policy: (v, w) target 0 while the person is "
    "within SIDE_M of the route and at most RANGE_M ahead along it, and until CLEAR_S after that "
    "(person_rule.py; true person position, no detection lag: an upper bound; evaluation only)",
)
parser.add_argument("--pace", action="store_true", help="do not run faster than real time (for watching)")
parser.add_argument(
    "--person_band",
    type=str,
    default="",
    metavar="true|vision|watch[,NAME=VALUE...]",
    help="on top of the policy: stop before the strip the person will walk through, cross it in one go when the "
    "person cannot reach the robot, never stop inside it (person_band.py, which also has the settings). true = "
    "true person position and velocity, vision = the detections the policy gets, watch = decide with the true "
    "person but never stop the robot, blocked_step_frac is then the share of steps it would stop; evaluation only",
)
parser.add_argument(
    "--person_table",
    type=str,
    default="",
    metavar="track|movers|true[,NAME=VALUE...]",
    help="on top of the policy: the person table (person_table.py: slow, stop, back up, side step, hand over) fed by "
    "camera detections followed on with the lidar (person_sense.py). movers = also moving lidar clusters the camera "
    "never named, true = the true person instead of the tracking (diagnosis only)",
)
parser.add_argument(
    "--dump_obs",
    type=int,
    default=0,
    help="save the actor observations and deterministic actions of the first N control steps of "
    "every env to <out>/obs_dump.npz (symmetry_check.py); 0 = off",
)
parser.add_argument(
    "--policy",
    choices=("net", "rule_backoff", "track"),
    default="net",
    help="net: the checkpoint's actor; rule_backoff: the rule baseline of rule_backoff.py (straight "
    "reverse like Nav2 BackUp, turn to the lookahead point, follow it; --checkpoint is still "
    "loaded but not used for actions). See ESCAPE.md; track: follow the route only, no lidar and no person",
)
add_launcher_args(parser)
args_cli = parser.parse_args()
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))


def main():
    import arena_spec as arena
    import crossing_eval
    import box_gap as bg
    import encounter as enc
    import escape_reward as esc
    import person_band
    import person_pilot
    import person_residual
    import person_rule
    import store_arena_env as sae
    import timeouts

    task_over, arena_over = arena.split_overrides(args_cli.set)
    if args_cli.dump_obs and (args_cli.still or args_cli.capped):
        raise SystemExit("--dump_obs records the trained policy's own actions: no --still/--capped")
    env_cfg = sae.StoreArenaEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.seed = args_cli.seed
    if args_cli.device:  # 배선 확인을 GPU 잠금 없이 CPU 에서 할 때
        env_cfg.sim.device = args_cli.device
    env_cfg.spec_overrides = task_over
    env_cfg.arena_overrides = arena_over
    os.makedirs(args_cli.out, exist_ok=True)

    with launch_simulation(env_cfg, args_cli):
        import numpy as np
        import torch
        from agent_cfg import GoalReachPPORunnerCfg
        from isaaclab_rl.rsl_rl import (
            RslRlVecEnvWrapper,
            check_rsl_rl_version,
            create_rsl_rl_runner,
            handle_deprecated_rsl_rl_cfg,
        )

        agent_cfg = GoalReachPPORunnerCfg()
        if args_cli.device:  # GPU 없이 CPU 로 배선을 볼 때 (train.py 와 같음)
            agent_cfg.device = args_cli.device
        if arena.ts.make_spec(task_over).critic_privileged:
            agent_cfg.obs_groups = {"actor": ["policy"], "critic": ["policy", "critic"]}
        agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, check_rsl_rl_version())
        raw = sae.StoreArenaEnv(env_cfg)
        env = RslRlVecEnvWrapper(raw, clip_actions=agent_cfg.clip_actions)
        runner = create_rsl_rl_runner(env, agent_cfg)
        # 평가는 액터만 쓴다. critic 관측 크기는 robot_max에 따라 달라서 학습 때와 다른 칸에서는 맞지 않는다
        runner.load(args_cli.checkpoint, load_cfg={"actor": True, "iteration": True})
        policy = runner.get_inference_policy(device=raw.device)
        if args_cli.still:

            def policy(_obs):
                cap = raw.v_cap if raw.cap_active else None
                return arena.ts.still_action(raw.num_envs, raw.device, v_cap=cap)

        elif args_cli.capped:
            if arena.ts.make_spec(task_over).speed_cap_obs or not raw.cap_active:
                raise ValueError("--capped needs speed_cap_obs=0 and a speed_cap_range set")
            trained = policy

            def policy(obs):
                return arena.ts.capped_action(trained(obs), raw.v_cap)

        rule = None
        if args_cli.policy == "rule_backoff":  # 규칙 후진 기준선 (ESCAPE.md)
            if args_cli.still or args_cli.capped or args_cli.dump_obs:
                raise SystemExit("--policy rule_backoff: no --still, --capped or --dump_obs")
            import rule_backoff as rule_mod  # rb 는 아래 궤적 기록이 쓰는 이름

            lim = arena.ts.ACTION_LIMITS
            rule = rule_mod.RuleBackoff(raw.num_envs, raw.step_dt, raw.device)

            def policy(_obs):
                top = raw.v_cap if raw.cap_active else torch.full_like(raw.v_cap, lim.v_max)
                target = rule.step(raw.lidar_ranges(), raw.la_ang, raw.robot_pose()[0], top)
                return rule_mod.to_action(target, top, lim.v_min, lim.w_max)

        elif args_cli.policy == "track":  # 경로만 따라가는 원래 주행 (사람 규칙끼리 견줄 때의 바탕)
            if args_cli.still or args_cli.capped or args_cli.dump_obs:
                raise SystemExit("--policy track: no --still, --capped or --dump_obs")
            import rule_backoff as rule_mod

            lim = arena.ts.ACTION_LIMITS

            def policy(_obs):
                return rule_mod.to_action(person_pilot.track_target(raw), person_pilot.cap_of(raw), lim.v_min, lim.w_max)

        raw.person_meter = person_pilot.PersonMeter(raw.num_envs, raw.device)
        # 평가 전용 막기 (하나만): 정책의 전진 목표 v 를 0 으로 바꾸는 규칙
        stops = {
            "front_stop": args_cli.front_stop,
            "closing_stop": args_cli.closing_stop,
            "person_stop": args_cli.person_stop,
            "person_path_stop": args_cli.person_path_stop,
            "person_band": args_cli.person_band,
            "person_table": args_cli.person_table,
        }
        stop_on = [k for k, v in stops.items() if v]
        if len(stop_on) > 1:
            raise SystemExit("one of --front_stop, --closing_stop, --person_stop, --person_path_stop, --person_band, --person_table at a time")
        stop_kind = stop_on[0] if stop_on else None
        if raw.arena.person_residual and (stop_on or args_cli.still or args_cli.capped or args_cli.policy != "net"):
            raise SystemExit("person_residual=1 already runs the person table under a residual checkpoint")
        if args_cli.closing_tune and stop_kind != "closing_stop":
            raise SystemExit("--closing_tune changes --closing_stop: give that too")
        stop_cfg = None
        if stop_kind:
            if args_cli.still:
                raise SystemExit(f"--{stop_kind} guards the policy's forward target: no --still")
            try:
                parse = {
                    "person_path_stop": person_rule.parse_path_stop,
                    "person_band": person_band.parse_band,
                    "person_table": person_pilot.parse,
                }.get(stop_kind, arena.ts.parse_front_stop)
                stop_cfg = parse(stops[stop_kind])
            except ValueError as e:
                raise SystemExit(f"--{stop_kind}: {e}") from e
            if stop_kind == "front_stop":
                raw.front_stop = stop_cfg
            elif stop_kind == "closing_stop":
                try:
                    tune = arena.ts.parse_closing_tune(args_cli.closing_tune)
                except ValueError as e:
                    raise SystemExit(f"--closing_tune: {e}") from e
                raw.closing_guard = raw.make_closing_guard(*stop_cfg, **tune)
            elif stop_kind == "person_path_stop":
                raw.path_stop = person_rule.PathStop(raw.num_envs, raw.step_dt, raw.device, *stop_cfg)
            elif stop_kind == "person_table":
                raw.person_table = person_pilot.PersonPilot(raw, *stop_cfg, seed=args_cli.seed)
            elif stop_kind == "person_band":
                raw.set_person_band(*stop_cfg)
            else:
                raw.person_stop = stop_cfg
        if raw.arena.person_residual:  # 규칙만인 판 (--person_table) 과 같은 자리에서 새로 붙임: 검출 잡음이 같은 순서로 나온다
            raw.person_table = person_residual.ResidualPilot(raw, args_cli.seed)
        # 막기가 걸린 스텝 수와 센 스텝 수 (env 마다 첫 E 개 에피소드의 스텝만)
        blocked_steps, guarded_steps = 0, 0

        def stop_report(kind):
            """eval.json 의 막기 칸: 끄면 None. blocked_step_frac 은 센 스텝 가운데 막힌 비율."""
            if kind != stop_kind:
                return None
            frac = round(blocked_steps / max(guarded_steps, 1), 5)
            if kind in ("person_band", "person_table"):
                return {"source": stop_cfg[0], **dataclasses.asdict(stop_cfg[1]), "blocked_step_frac": frac}
            second = "side_m" if kind == "person_path_stop" else "half_width_deg"
            out = {
                "range_m": stop_cfg[0],
                second: stop_cfg[1],
                "blocked_step_frac": frac,
            }
            if kind == "closing_stop":
                g = raw.closing_guard
                out.update(
                    lookback_steps=g.back,
                    spread_deg=g.spread_deg,
                    closing_mps=g.closing_mps,
                    hold_steps=g.hold_steps,
                    lidar_x_m=g.lidar_x,
                    noise_m=g.noise_m,
                    min_rays=g.min_rays,
                )
            if kind == "person_stop":
                out["min_speed_mps"] = arena.ts.MOVING_MIN_MPS
            if kind == "person_path_stop":
                out.update(clear_s=stop_cfg[2], wait_s=stop_cfg[3] if len(stop_cfg) > 3 else None)
            return out

        routes = raw.routes
        n_boxes = torch.as_tensor(
            (~np.isnan(routes.obstacle_xy[..., 0])).sum(-1), device=raw.device
        )  # 경로별
        n, E = args_cli.num_envs, args_cli.episodes
        ep_done = torch.zeros(n, dtype=torch.long, device=raw.device)
        keys = ("success", "collision", "oob", "timeout")
        by_boxes = {}  # 경로의 박스 수 -> 결과 개수
        succ_times, succ_ratio, lidar_min = [], [], float("inf")
        K = min(args_cli.track, n)
        traj = {"xy": [], "done": [], "route": [], "cmd": [], "mover_xy": [], "mover_on": []}
        traj.update(robot_xy=[], robot_on=[], outcome=[])  # outcome: 끝난 스텝에 키 인덱스, 아니면 -1
        traj.update(pose=[], next_pose=[])  # (x, y, yaw): 스텝 끝 (끝난 스텝도 옮기기 전), 다음 스텝의 시작
        traj.update(front_m=[])  # 정면 30 deg 이내 최소 라이다 거리
        traj.update(w_body=[])  # 측정 yaw 속도 (인계 시작은 돌면서 시작)
        n_rays = raw.lidar_ranges().shape[1]  # 레이는 -180 deg 부터: 정면은 n_rays // 2
        front = slice(n_rays // 2 - n_rays // 12, n_rays // 2 + n_rays // 12 + 1)

        def pose_now():
            at, yaw = raw.robot_pose()
            return torch.cat((at, yaw[:, None]), -1)[:K].cpu().numpy()

        # 센 에피소드별: 최소 mover 간격, 최소 로봇 간격, 결과 인덱스, 충돌 원인
        gaps, rgaps, codes, hits = [], [], [], []
        grazes, corners = [], []  # 센 에피소드별: 스침 충돌만 여부, 코너 시작 여부
        # 센 에피소드별: env, 명령 w 부호 반전 수 (nav_bench doridori), 길이
        ep_env, flips, ep_len = [], [], []
        handovers = []  # 센 에피소드별: 인계 시작 여부 (handover_start_prob)
        # 센 에피소드별 만남 지표 (encounter.py) 와 시나리오 이름 인덱스 (-1: 시나리오 아님)
        enc_eps = {"min_gap": [], "enc_s": [], "enc_seen": [], "deadlock": []}
        scen_ids = []
        ghost_kinds = []  # 센 에피소드별 자기 대국 짝 종류 (ghost_spec.KINDS, -1: 짝 아님)
        stuck_eps = {"kind": [], "esc_s": [], "row": []}  # 센 에피소드별 막힘 시작 (escape_env)
        crosses = []  # 센 에피소드별 (건넘 구간, 건넘이 경로를 덮음) (mover_cross_prob)
        # 센 에피소드별 경로 위 통로 박스의 가장 작은 지나갈 틈 (box_gap, 없으면 NaN)
        route_gap, box_gaps = bg.route_gaps(routes.obstacle_gap), []
        if raw.scen is not None:
            scen_of = torch.repeat_interleave(
                torch.arange(len(raw.scen_names), device=raw.device), raw.scen["count"]
            )
        obs = env.get_observations()
        # env 마다 첫 에피소드의 초기 장면 해시 (계획 7-1: 같으면 에피소드 짝 비교)
        scene_hash = raw.scene_hashes()
        splus_eps = []  # 센 에피소드별 S+ 여부
        bands = []  # 띠 규칙의 에피소드 끝 상태 (person_band.STATE, 선 시간 합, 띠 구간까지 남은 경로)
        meters, tables = [], []  # 반응 시간 (person_pilot.PersonMeter.last), 표의 상태별 시간과 넘김 (PersonPilot.last)
        splus_d, splus_wait = [], []  # 출발 거리 d, 사람이 끝까지 출발하지 않았는지
        route = raw.route.clone()
        first_pose = pose_now()
        step = 0
        dump_obs, dump_act = [], []  # --dump_obs: 앞쪽 스텝의 액터 관측과 결정적 행동
        shown = time.monotonic()
        while True:
            with torch.inference_mode():
                act = policy(obs)
                if step < args_cli.dump_obs:
                    dump_obs.append(obs["policy"].cpu().numpy())
                    dump_act.append(act.cpu().numpy())
                obs, _, dones, _ = env.step(act)
            if args_cli.pace:  # 창으로 볼 때: 제어 스텝을 실제 시간보다 빠르게 넘기지 않음
                time.sleep(max(0.0, raw.step_dt - (time.monotonic() - shown)))
                shown = time.monotonic()
            step += 1
            if rule is not None:
                rule.reset(dones.bool())
            if stop_kind:
                live = ep_done < E  # 이 스텝이 센 에피소드에 드는 env
                blocked_steps += int((raw.front_blocked & live).sum())
                guarded_steps += int(live.sum())
            d = dones.bool()
            lidar_min = min(lidar_min, float(raw.lidar_ranges().min()))
            counted = d & (ep_done < E)
            if counted.any():
                outs = (
                    raw.success,
                    raw.collided,
                    raw.oob,
                    ~(raw.success | raw.collided | raw.oob),
                )
                for b in n_boxes[route[counted]].unique().tolist():
                    sel = counted & (n_boxes[route] == b)
                    row = by_boxes.setdefault(int(b), dict.fromkeys(keys, 0))
                    for k, o in zip(keys, outs, strict=True):
                        row[k] += int((o & sel).sum())
                gaps += raw.last_ep_mover_gap[counted].tolist()
                rgaps += raw.last_ep_robot_gap[counted].tolist()
                hits += raw.last_ep_hit_kind[counted].tolist()
                grazes += raw.graze_only[counted].tolist()
                corners += raw.last_ep_corner[counted].tolist()
                if raw.person_band is not None:
                    bands += raw.last_ep_band[counted].tolist()
                meters += raw.person_meter.last[counted].tolist()
                if raw.person_table is not None:
                    tables += raw.person_table.last[counted].tolist()
                handovers += raw.last_ep_handover[counted].tolist()
                for k_ in enc_eps:
                    enc_eps[k_] += raw.last_ep_enc[k_][counted].tolist()
                pick = raw.last_ep_scen[counted]
                if raw.scen is not None:
                    pick = torch.where(pick >= 0, scen_of[pick.clamp(min=0)], -1)
                scen_ids += pick.tolist()
                ghost_kinds += raw.last_ep_ghost_kind[counted].tolist()
                crosses += raw.last_ep_cross[counted].tolist()
                splus_eps += raw.last_ep_splus[counted].tolist()
                splus_d += raw.last_ep_splus_d[counted].tolist()
                splus_wait += raw.last_ep_splus_wait[counted].tolist()
                for k_, v in raw.stuck_records(counted).items():
                    stuck_eps[k_] += v
                box_gaps += route_gap[route[counted].cpu().numpy()].tolist()
                ep_env += counted.nonzero()[:, 0].tolist()
                flips += raw.last_ep_cmd_flips[counted].tolist()
                ep_len += raw.last_ep_len_s[counted].tolist()
                code = torch.stack(outs, -1).float().argmax(-1)
                codes += code[counted].tolist()
                s = raw.success & counted
                succ_times += raw.last_ep_len_s[s].tolist()
                # 에피소드 시간 vs 최고속도로 가는 전역 경로 시간
                path_s = (
                    torch.as_tensor(routes.total, device=raw.device)[route[s]]
                    / raw.last_ep_cap[s]
                )
                succ_ratio += (raw.last_ep_len_s[s] / path_s).tolist()
            ep_done += d.long()
            o_all = torch.stack(
                (raw.success, raw.collided, raw.oob, ~(raw.success | raw.collided | raw.oob)), -1
            ).float().argmax(-1)
            traj["outcome"].append(torch.where(d, o_all, -1)[:K].cpu().numpy())
            pos, _ = raw.robot_pose()
            traj["xy"].append(pos[:K].cpu().numpy())
            traj["pose"].append(raw.end_pose[:K].cpu().numpy())
            traj["next_pose"].append(pose_now())
            traj["done"].append(d[:K].cpu().numpy())
            traj["route"].append(route[:K].cpu().numpy())
            traj["cmd"].append(raw.cmd[:K].cpu().numpy())
            if stop_kind:  # 이 스텝에 막기가 전진 목표를 0 으로 했는지
                traj.setdefault("blocked", []).append(raw.front_blocked[:K].cpu().numpy())
            traj["w_body"].append(raw.body_velocity()[:K, 1].cpu().numpy())
            traj["front_m"].append(raw.lidar_ranges()[:K, front].amin(-1).cpu().numpy())
            ms_state = raw.mover_state()
            traj["mover_xy"].append(torch.stack([m[0][:K] for m in ms_state], 1).cpu().numpy())
            traj["mover_on"].append(torch.stack([m[3][:K] for m in ms_state], 1).cpu().numpy())
            rb = raw.robot_state() or [(pos * 0 + 9.0, None, pos[:, 0] < -1)]  # 없으면 부재 하나
            traj["robot_xy"].append(torch.stack([b[0][:K] for b in rb], 1).cpu().numpy())
            traj["robot_on"].append(torch.stack([b[2][:K] for b in rb], 1).cpu().numpy())
            route = raw.route.clone()
            if bool((ep_done >= E).all()):
                break
            if step > 20 * raw.max_episode_length * E:
                print("[PLAY] step limit reached")
                break

        total = {k: sum(r[k] for r in by_boxes.values()) for k in keys}
        gaps, rgaps, codes = np.array(gaps), np.array(rgaps), np.array(codes)

        def split_by_gap(g, none_label):
            bins = {none_label: np.isinf(g)}
            edges = (-np.inf, 0.10, 0.25, 0.50, np.inf)  # 0 미만: 중심이 사람 안
            for lo, hi in zip(edges[:-1], edges[1:], strict=True):
                bins[f"gap {lo:.2f}-{hi:.2f} m"] = (g >= lo) & (g < hi) & ~np.isinf(g)
            out = {}
            for name, sel in bins.items():
                row = {k: int(((codes == i) & sel).sum()) for i, k in enumerate(keys)}
                row["success_rate"] = round(row["success"] / max(int(sel.sum()), 1), 4)
                out[name] = row
            return out

        by_gap = split_by_gap(gaps, "no mover")
        grazes, corners = np.array(grazes, dtype=bool), np.array(corners, dtype=bool)
        handovers = np.array(handovers, dtype=bool)

        def rates_of(sel):
            m = max(int(sel.sum()), 1)
            return {"episodes": int(sel.sum()),
                    **{k: round(float(((codes == i) & sel).sum()) / m, 4)
                       for i, k in enumerate(keys)}}
        flips, ep_len = np.array(flips), np.array(ep_len)

        def flips_per_min(sel):
            minutes = float(ep_len[sel].sum()) / 60.0
            return round(float(flips[sel].sum()) / minutes, 2) if minutes > 0 else None

        hits = np.array(hits)
        coll = codes == keys.index("collision")
        by_hit = {kind: int((coll & (hits == i)).sum()) for i, kind in enumerate(sae.HIT_KINDS)}
        n_ep = max(sum(total.values()), 1)
        report = {
            "checkpoint": args_cli.checkpoint,
            "num_envs": n,
            "episodes": n_ep,
            "rates": {k: round(v / n_ep, 4) for k, v in total.items()},
            "by_boxes_on_route": {
                b: {**r, "success_rate": round(r["success"] / max(sum(r.values()), 1), 4)}
                for b, r in sorted(by_boxes.items())
            },
            "by_mover_gap": by_gap,
            "by_robot_gap": split_by_gap(rgaps, "no robot"),
            # 충돌 순간 로봇 중심에 가장 가까운 것 (벽/선반, 박스, mover, 로봇)
            "collisions_by_nearest": by_hit,
            # 접촉 센서가 놓친 충돌: 발자국 여유 <= graze_m
            "collisions_graze_only": int(grazes.sum()),
            # 경로 반대쪽을 보고 벽 근처에서 시작한 에피소드 (corner_start_prob)
            "by_start": {
                "corner": rates_of(corners),
                "handover": rates_of(handovers),
                "other": rates_of(~corners & ~handovers),
            },
            "success_time_s_mean": round(float(np.mean(succ_times)), 2) if succ_times else None,
            "success_time_s_p90": round(float(np.percentile(succ_times, 90)), 2)
            if succ_times
            else None,
            "success_time_over_path_at_vmax_mean": round(float(np.mean(succ_ratio)), 3)
            if succ_ratio
            else None,
            "lidar_min_m": round(lidar_min, 4),
            # 주행 분당 명령 w 부호 반전 (nav_bench doridori, |w| < flip_deadband 건너뜀): 전체와
            # 성공 에피소드
            "w_flips_per_min": flips_per_min(np.ones(len(flips), dtype=bool)),
            "w_flips_per_min_success": flips_per_min(codes == 0),
            "still": bool(args_cli.still),
            "capped": bool(args_cli.capped),
            # 평가 전용 막기 (--front_stop, --closing_stop, --person_stop, --person_path_stop): 끄면 None
            **{k: stop_report(k) for k in stops},
            "spec_overrides": task_over,
            "arena_overrides": arena_over,
            # env 마다 첫 에피소드 초기 장면 해시를 env 순서로 이은 것의 sha256 (episodes.npz env_scene_hash)
            "scene_hash_all": hashlib.sha256("".join(scene_hash).encode()).hexdigest(),
            "splus_rate": round(float(np.mean(splus_eps)), 4) if splus_eps else None,
            # S+ 학습 섞기 리셋 집계 (store_arena_env.splus_counts, 센 에피소드 뒤의 리셋도 포함)
            "splus_counts": raw.splus_counts.tolist(),
        }
        tz = {k: np.stack(v) for k, v in traj.items()}
        tz.update(dt=raw.step_dt, node_xy=raw.graph.xy, node_names=np.array(raw.graph.names))
        # env 마다 첫 E 개 에피소드: env 는 모두가 E 개가 될 때까지 계속 돎
        rows = timeouts.classify(tz, raw.max_episode_length * raw.step_dt, max_episodes=E)
        # 추적 env 의 시간초과를 주변 상황별로: alone 은 정책 자체 문제
        # 플릿 로봇 만남: 최소 몸체 간격 분포, 첫 만남 시간, 교착 (기준은 encounter.py)
        report["robot_encounter"] = enc.summary(**enc_eps)
        scen_ids = np.array(scen_ids)
        report["by_scenario"] = {
            name: {**rates_of(scen_ids == i),
                   **enc.summary(**{k_: np.array(v)[scen_ids == i] for k_, v in enc_eps.items()})}
            for i, name in enumerate(raw.scen_names)
        }
        if raw.ghost:
            import ghost_spec

            gk = np.array(ghost_kinds)
            report["by_ghost_kind"] = {
                name: rates_of(gk == i) for i, name in enumerate(ghost_spec.KINDS)
            }
        crosses = np.array(crosses, dtype=bool).reshape(-1, 2)
        report["by_crossing"] = crossing_eval.rates_by_cross(
            codes, crosses[:, 0], crosses[:, 1], keys
        )
        # 경로 위 통로 박스의 지나갈 틈별 결과와 통로 안 통과 비율 (box_gap)
        report["by_gap"] = bg.by_gap(np.array(box_gaps), codes, keys)
        report["in_aisle_pass"] = bg.in_aisle_pass(np.array(box_gaps), codes)
        # 막힘 시작 종류별 빠져나옴과 결과 (escape_reward.summary, ESCAPE.md)
        st_kind, st_esc = np.array(stuck_eps["kind"]), np.array(stuck_eps["esc_s"], dtype=float)
        st_row = np.array(stuck_eps["row"])
        report["policy"] = args_cli.policy  # net, rule_backoff 또는 track
        react = np.array(meters, dtype=float).reshape(-1, 2)
        came = ~np.isnan(react[:, 0])  # 사람이 다가온 적이 있는 에피소드
        slowed = np.isfinite(react[:, 0])
        report["person_reaction"] = {
            "approached": int(came.sum()),
            "reacted": int(slowed.sum()),
            "already_slow": int((react[:, 1] > 0).sum()),
            "react_s_median": round(float(np.median(react[slowed, 0])), 2) if slowed.any() else None,
            "react_s_p90": round(float(np.percentile(react[slowed, 0], 90)), 2) if slowed.any() else None,
        }
        if tables:
            tab = np.array(tables)
            names = (*person_pilot.pt.NAMES, "handed_over")
            report["person_table_use"] = {k: round(float(v), 3) for k, v in zip(names, tab.mean(0), strict=True)}
        if raw.arena.person_residual:
            report["person_residual"] = {
                "step": person_residual.STEP, "look_s": person_residual.LOOK_S,
                **dict(zip(person_residual.STATS, raw.person_table.stats.tolist(), strict=True)),
            }
        if raw.stuck is not None:
            import stuck_spec

            report["stuck_table"] = raw.stuck_digest
            report["by_stuck_kind"] = esc.summary(
                st_kind, st_esc, codes, keys, stuck_spec.KINDS, raw.arena.escape_s, st_row
            )
        report["timeouts_tracked"] = {k: sum(r["kind"] == k for r in rows) for k in timeouts.KINDS}
        report["alone_timeouts"] = timeouts.alone_summary(tz, rows, max_episodes=E)
        with open(os.path.join(args_cli.out, "eval.json"), "w", encoding="utf-8") as f:
            json.dump(report, f, indent=1)
        # 센 에피소드별 (같은 시드 실행 짝짓기용: 피할 수 없는 실패)
        np.savez_compressed(
            os.path.join(args_cli.out, "episodes.npz"),
            env=np.array(ep_env),
            code=codes,
            keys=np.array(keys),
            flips=flips,
            length_s=ep_len,
            hit_kind=hits,
            hit_kinds=np.array(sae.HIT_KINDS),
            graze=np.array(grazes, dtype=bool),  # 접촉 센서가 아니라 발자국 여유로 끝난 충돌
            scenario=scen_ids,
            scenario_names=np.array(raw.scen_names),
            cross=crosses[:, 0],
            cross_path=crosses[:, 1],
            **{f"enc_{k_}": np.array(v) for k_, v in enc_eps.items()},
            box_gap_m=np.array(box_gaps, dtype=float),
            splus=np.array(splus_eps, dtype=bool),
            splus_d=np.array(splus_d, dtype=float),
            splus_waiting=np.array(splus_wait, dtype=bool),
            env_scene_hash=np.array(scene_hash),  # env 번호 순서, 첫 에피소드의 것
            person_react=react,
            person_table_use=np.array(tables, dtype=float),
            stuck_kind=st_kind,
            stuck_escape_s=st_esc,
            stuck_row=st_row,
            **({"band_end": np.array(bands), "band_names": np.array((*person_band.STATE, "held_s", "left_m"))}
               if raw.person_band is not None else {}),
        )
        np.savez_compressed(
            os.path.join(args_cli.out, "rollouts.npz"),
            **{k: v for k, v in tz.items() if k != "dt"},
            first_pose=first_pose,
            path=routes.path,
            npts=routes.npts,
            obstacle_xy=routes.obstacle_xy,
            obstacle_sizes=np.array(routes.obstacle_sizes),
            boxes=np.array([(b.x0, b.y0, b.x1, b.y1) for b in raw.boxes]),
            dt=raw.step_dt,
        )
        if dump_obs:
            # (스텝, env, 항목): symmetry_check.py 가 spec_overrides 로 관측 배치를 되살림
            np.savez_compressed(
                os.path.join(args_cli.out, "obs_dump.npz"),
                obs=np.stack(dump_obs),
                actions=np.stack(dump_act),
                spec_overrides=json.dumps(task_over),
                checkpoint=args_cli.checkpoint,
            )
        print("[PLAY]", json.dumps(report))
        env.close()


if __name__ == "__main__":
    main()
