"""x_cross B단계 진단 실행 (결정적, headless, 학습 없음).

play.py 와 같은 env 설정 · 결정적 정책으로 env 마다 첫 에피소드 하나를 돌리고, 스텝마다 사람 몸체 간격,
사람이 관측 섹터 최솟값인지, 속도, critic 값 V(s), S+ 출발 상태를 기록한다. critic 은 학습 때와 같은
robot_max 칸 수로 맞추려고 특권 관측 뒤에 없는 로봇 칸 (0) 을 덧붙인다 (--critic_pad).
결과: <out>/xcross.json (요약), <out>/steps.npz (스텝 기록, 크다), <out>/episodes.npz.
"""

import argparse
import json
import os
import sys

import warp as wp

wp.config.enable_backward = False

from isaaclab.app import add_launcher_args, launch_simulation  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--checkpoint", type=str, required=True)
parser.add_argument("--out", type=str, required=True)
parser.add_argument("--num_envs", type=int, default=4096)
parser.add_argument("--seed", type=int, default=7)
parser.add_argument("--critic_pad", type=int, default=0, help="zeros appended to the critic group")
parser.add_argument("--gamma", type=float, default=0.99)
parser.add_argument("--set", action="append", default=[], metavar="FIELD=VALUE")
add_launcher_args(parser)
args_cli = parser.parse_args()
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))


def main():
    import arena_spec as arena
    import store_arena_env as sae

    task_over, arena_over = arena.split_overrides(args_cli.set)
    env_cfg = sae.StoreArenaEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.seed = args_cli.seed
    env_cfg.spec_overrides = task_over
    env_cfg.arena_overrides = arena_over
    os.makedirs(args_cli.out, exist_ok=True)

    with launch_simulation(env_cfg, args_cli):
        import numpy as np
        import torch
        from agent_cfg import GoalReachPPORunnerCfg
        from goal_reach_env import LIDAR_POS
        from isaaclab_rl.rsl_rl import (
            RslRlVecEnvWrapper,
            check_rsl_rl_version,
            create_rsl_rl_runner,
            handle_deprecated_rsl_rl_cfg,
        )

        import xcross_diag as X

        ts = arena.ts
        spec = ts.make_spec(task_over)
        agent_cfg = GoalReachPPORunnerCfg()
        if spec.critic_privileged:
            agent_cfg.obs_groups = {"actor": ["policy"], "critic": ["policy", "critic"]}
        agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, check_rsl_rl_version())
        raw = sae.StoreArenaEnv(env_cfg)
        if raw.splus is None or not raw.arena.mover_splus_only:
            raise SystemExit("x_cross needs --set mover_splus_prob=1 --set mover_splus_only=1")
        env = RslRlVecEnvWrapper(raw, clip_actions=agent_cfg.clip_actions)
        runner = create_rsl_rl_runner(env, agent_cfg)
        runner.load(args_cli.checkpoint, load_cfg={"actor": True, "iteration": True})
        policy = runner.get_inference_policy(device=raw.device)
        ck = torch.load(args_cli.checkpoint, map_location=raw.device, weights_only=False)
        csd = {k: v.float() for k, v in ck["critic_state_dict"].items() if torch.is_tensor(v)}

        n, dev = raw.num_envs, raw.device
        person = sae.ms.MOVERS[0]
        n_rays = raw.lidar_ranges().shape[1]
        keys = ("success", "collision", "oob", "timeout")
        done_once = torch.zeros(n, dtype=torch.bool, device=dev)
        code = torch.full((n,), -1, dtype=torch.long, device=dev)
        hit_kind = torch.full((n,), -1, dtype=torch.long, device=dev)
        length = torch.zeros(n, dtype=torch.long, device=dev)
        terms_sum = {}
        trig_step = torch.full((n,), -1, dtype=torch.long, device=dev)
        orig_reset = raw._reset_idx

        def reset_hook(env_ids):  # 리셋이 지우기 전에 첫 에피소드의 항별 합을 남김
            if env_ids is not None and len(raw.ep_reward_terms):
                ids = torch.as_tensor(env_ids, device=dev)
                first = ids[~done_once[ids]]
                for k_, v in raw.ep_reward_terms.items():
                    terms_sum.setdefault(k_, torch.full((n,), float("nan"), device=dev))
                    terms_sum[k_][first] = v[first]
            return orig_reset(env_ids)

        raw._reset_idx = reset_hook
        obs = env.get_observations()
        splus_on = raw.splus_on.clone()
        splus_d = raw.splus_d.clone()
        route0 = raw.route.clone()
        s_gap = raw.splus["s_gap"][route0].clone()
        rec = {k_: [] for k_ in ("gap", "caught", "v", "w", "cmd_v", "cmd_w", "value", "rem",
                                 "wait", "rx", "ry", "px", "py", "seen_ok")}
        lx, ly = LIDAR_POS[0], LIDAR_POS[1]
        step = 0
        while True:
            with torch.inference_mode():
                xy, yaw = raw.robot_pose()
                pos, _, _, act = raw.mover_state()[0]
                fxy, half = arena.footprint_box(xy, yaw, raw.arena.footprint_x, raw.arena.footprint_y)
                gap = arena.cylinder_clearance(fxy, yaw, half, pos, person.radius)
                gap = torch.where(act, gap, torch.full_like(gap, float("inf")))
                c, s_ = torch.cos(yaw), torch.sin(yaw)
                origin = torch.stack((xy[:, 0] + c * lx - s_ * ly, xy[:, 1] + s_ * lx + c * ly), -1)
                rp = X.person_ray_ranges(origin, yaw, pos, person.radius, n_rays)
                rp = torch.where(act[:, None], rp, torch.full_like(rp, float("inf")))
                ranges = raw.obs_lidar_ranges()
                caught = X.person_is_sector_min(ranges, rp, spec.lidar_sectors, spec.lidar_obs_max)
                # 맞는지 확인: 사람을 맞히는 레이는 사람보다 멀리 볼 수 없다
                hitr = torch.isfinite(rp) & (rp <= spec.lidar_obs_max)
                lid = torch.nan_to_num(raw.lidar_ranges(), nan=9.0, posinf=9.0)
                seen_ok = torch.where(hitr, (lid <= rp + X.MATCH_TOL_M).float(), torch.nan)
                seen_ok = torch.nanmean(seen_ok, -1)
                crit = obs["critic"]
                if args_cli.critic_pad:
                    crit = torch.cat((crit, crit.new_zeros(n, args_cli.critic_pad)), -1)
                value = X.critic_value(csd, torch.cat((obs["policy"], crit), -1))
                vel = raw.body_velocity()
                live = ~done_once
                for k_, val in (("gap", gap), ("caught", caught.float()), ("v", vel[:, 0]),
                                ("w", vel[:, 1]), ("cmd_v", raw.cmd[:, 0]), ("cmd_w", raw.cmd[:, 1]),
                                ("value", value), ("rem", raw.splus_remaining()),
                                ("wait", raw.splus_wait.float()), ("rx", xy[:, 0]), ("ry", xy[:, 1]),
                                ("px", pos[:, 0]), ("py", pos[:, 1]), ("seen_ok", seen_ok)):
                    val = torch.where(live, val.float(), torch.full_like(val.float(), float("nan")))
                    rec[k_].append(val.cpu().numpy().astype(np.float32))
                waiting = raw.splus_wait.clone()
                act_ = policy(obs)
                obs, _, dones, _ = env.step(act_)
                # 이번 스텝 _pre_physics_step 에서 출발한 env (남은 거리는 이 스텝 기록의 rem)
                went = waiting & ~raw.splus_wait & live & ~dones.bool()
                trig_step = torch.where(went, step, trig_step)
            step += 1
            d = dones.bool()
            new = d & live
            if new.any():
                outs = torch.stack(
                    (raw.success, raw.collided, raw.oob, ~(raw.success | raw.collided | raw.oob)), -1
                ).float().argmax(-1)
                code = torch.where(new, outs, code)
                hit_kind = torch.where(new, raw.last_ep_hit_kind, hit_kind)
                length = torch.where(new, torch.full_like(length, step), length)
                done_once |= new
            if bool(done_once.all()):
                break
            if step > 20 * raw.max_episode_length:
                print("[XCROSS] step limit reached")
                break

        arr = {k_: np.stack(v) for k_, v in rec.items()}  # (T, n)
        L = length.cpu().numpy()
        code_np, hk = code.cpu().numpy(), hit_kind.cpu().numpy()
        trig = trig_step.cpu().numpy()
        cols = np.arange(n)
        # 출발 판정에 쓴 남은 거리 = 출발 스텝 직전 관측 때의 rem (같은 prog)
        trig_rem_np = np.where(trig >= 0, arr["rem"][np.clip(trig, 0, len(arr["rem"]) - 1), cols],
                               np.nan)
        np.savez_compressed(os.path.join(args_cli.out, "steps.npz"), **arr, length=L)
        np.savez_compressed(
            os.path.join(args_cli.out, "episodes.npz"),
            code=code_np, keys=np.array(keys), hit_kind=hk, hit_kinds=np.array(sae.HIT_KINDS),
            length=L, splus_on=splus_on.cpu().numpy(), splus_d=splus_d.cpu().numpy(),
            s_gap=s_gap.cpu().numpy(), route=route0.cpu().numpy(), trig_step=trig,
            trig_rem=trig_rem_np,
            **{f"term_{k_}": v.cpu().numpy() for k_, v in terms_sum.items()},
        )
        meta = {
            "checkpoint": args_cli.checkpoint, "num_envs": n, "seed": args_cli.seed,
            "critic_pad": args_cli.critic_pad, "gamma": args_cli.gamma, "steps": step,
            "step_dt": raw.step_dt, "spec_overrides": task_over, "arena_overrides": arena_over,
            "w_collision": spec.w_collision, "w_time": spec.w_time,
        }
        with open(os.path.join(args_cli.out, "run_meta.json"), "w", encoding="utf-8") as f:
            json.dump(meta, f, indent=1)
        print("[XCROSS] done", json.dumps(meta))
        env.close()


if __name__ == "__main__":
    main()
