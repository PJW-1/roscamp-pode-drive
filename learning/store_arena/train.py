"""매장 아레나 정책을 rsl_rl PPO 로 Newton 에서 학습한다 (headless, 청크 단위).

PPO 설정은 goal_reach 와 같고, 청크마다 --resume <model_*.pt> 로 이전 가중치와 옵티마이저를 이어 받아
--out 에 metrics.csv, model_*.pt, 텐서보드, run.json 을 쓴다 (run_train.sh 참고).
"""

import argparse
import dataclasses
import json
import os
import sys
import time

import warp as wp

wp.config.enable_backward = False  # Isaac Lab train.py 와 같이 adjoint 커널 생략

from isaaclab.app import add_launcher_args, launch_simulation  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--num_envs", type=int, default=4096)
parser.add_argument("--max_iterations", type=int, default=300)
parser.add_argument("--seed", type=int, default=42)
parser.add_argument("--out", type=str, required=True)
parser.add_argument("--resume", type=str, default="", help="model_*.pt of the previous chunk")
parser.add_argument(
    "--init",
    type=str,
    default="",
    help="start from these weights without the optimizer state (a widen_checkpoint.py output, "
    "or a plain checkpoint for the control run of the same recipe comparison)",
)
parser.add_argument(
    "--init_std",
    type=str,
    default="0",
    help="with --init: set the action std to this value, or to v,w values (exploration reset for "
    "a converged checkpoint whose std has shrunk); 0 keeps the std of the checkpoint",
)
parser.add_argument(
    "--gamma",
    type=float,
    default=0.0,
    help="PPO discount factor; 0 keeps agent_cfg (0.99, a horizon of 5 s at 20 Hz)",
)
parser.add_argument(
    "--entropy_coef", type=float, default=-1.0, help="PPO entropy bonus; negative keeps agent_cfg"
)
parser.add_argument(
    "--set", action="append", default=[], metavar="FIELD=VALUE", help="TaskSpec/ArenaSpec field"
)
parser.add_argument(
    "--symmetry",
    choices=("off", "aug", "loss", "both"),
    default="off",
    help="left-right mirror (goal_reach/symmetry.py) through the rsl_rl symmetry extension: "
    "aug = mirrored copies in every mini-batch, loss = mirror loss on the action mean, both",
)
parser.add_argument(
    "--mirror_loss_coeff",
    type=float,
    default=1.0,
    help="weight of the mirror loss with --symmetry loss|both (run_config.MIRROR_LOSS_COEFF)",
)
parser.add_argument(
    "--caps_temporal",
    type=float,
    default=0.0,
    help="CAPS temporal loss weight (goal_reach/caps_ppo.py): MSE of the action mean at t and t+1; "
    "all --caps_* 0 keeps the stock rsl_rl PPO",
)
parser.add_argument(
    "--caps_spatial",
    type=float,
    default=0.0,
    help="CAPS spatial loss weight: MSE of the action mean at obs and at obs + noise",
)
parser.add_argument(
    "--caps_sigma",
    type=float,
    default=0.0,
    help="std of the --caps_spatial noise, in units of the actor's normalised observations",
)
parser.add_argument(
    "--imitate_band",
    type=str,
    default="",
    metavar="NAME=VALUE[,...]",
    help="imitate the strip rule (person_band.py, true person state) instead of PPO: the policy drives, the answer is "
    "a stop where the rule would hold and the --init policy elsewhere (band_imitation.py); the value is the rule's "
    "settings, e.g. rest_s=0.5. Needs --init; no --resume, --init_std, --symmetry or --caps_*",
)
parser.add_argument(
    "--imitate_huber",
    type=float,
    default=0.0,
    help="with --imitate_band: the squared error becomes linear above this action difference (band_imitation.imitation_loss); 0 = squared",
)
parser.add_argument(
    "--imitate_table",
    action="store_true",
    help="like --imitate_band with the person table (person_table.py, fused camera and lidar track) as the teacher: "
    "its answer on top of the --init policy. Needs --set fusion_obs=1",
)
add_launcher_args(parser)
args_cli = parser.parse_args()
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))


def main():
    import arena_spec as arena
    import run_config
    import store_arena_env as sae

    init_std = run_config.parse_init_std(args_cli.init_std)
    sym_settings = run_config.symmetry_settings(args_cli.symmetry, args_cli.mirror_loss_coeff)
    caps = (args_cli.caps_temporal, args_cli.caps_spatial, args_cli.caps_sigma)
    caps_settings = run_config.caps_settings(*caps)
    if max(init_std) > 0 and (args_cli.resume or not args_cli.init):
        raise SystemExit("--init_std needs --init and no --resume (a resumed chunk keeps its std)")
    band = None
    if args_cli.imitate_band or args_cli.imitate_table:
        if args_cli.resume or not args_cli.init or max(init_std) > 0 or sym_settings or caps_settings:
            raise SystemExit("--imitate_* needs --init and no --resume, --init_std, --symmetry or --caps_*")
        if args_cli.imitate_band and args_cli.imitate_table:
            raise SystemExit("--imitate_band and --imitate_table cannot be combined")
    if args_cli.imitate_band:
        import person_band

        band = person_band.parse_band("watch," + args_cli.imitate_band)
    if args_cli.imitate_huber < 0 or (args_cli.imitate_huber and not (band or args_cli.imitate_table)):
        raise SystemExit("--imitate_huber needs --imitate_band or --imitate_table and a value >= 0")
    task_over, arena_over = arena.split_overrides(args_cli.set)
    if args_cli.imitate_table and not task_over.get("fusion_obs"):
        raise SystemExit("--imitate_table needs --set fusion_obs=1")
    imitate = bool(band) or args_cli.imitate_table
    residual = bool(arena_over.get("person_residual"))
    if residual and (imitate or caps_settings or args_cli.init or args_cli.resume):
        raise SystemExit("person_residual=1 learns from zero: no --init, --resume, --imitate_* or --caps_*")
    env_cfg = sae.StoreArenaEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.seed = args_cli.seed
    if args_cli.device:  # 배선 확인을 GPU 잠금 없이 CPU 에서 할 때
        env_cfg.sim.device = args_cli.device
    env_cfg.spec_overrides = task_over
    env_cfg.arena_overrides = arena_over
    os.makedirs(args_cli.out, exist_ok=True)
    out = os.path.abspath(args_cli.out)
    env_cfg.metrics_csv = os.path.join(out, "metrics.csv")
    if os.path.exists(env_cfg.metrics_csv):
        os.remove(env_cfg.metrics_csv)

    with launch_simulation(env_cfg, args_cli):
        import torch
        from agent_cfg import GoalReachPPORunnerCfg
        from isaaclab_rl.rsl_rl import (
            RslRlVecEnvWrapper,
            check_rsl_rl_version,
            create_rsl_rl_runner,
            handle_deprecated_rsl_rl_cfg,
        )

        agent_cfg = GoalReachPPORunnerCfg()
        agent_cfg.experiment_name = "pode_store_arena"
        agent_cfg.max_iterations = args_cli.max_iterations
        agent_cfg.seed = args_cli.seed
        if args_cli.device:
            agent_cfg.device = args_cli.device
        if args_cli.gamma > 0:
            agent_cfg.algorithm.gamma = args_cli.gamma
        if args_cli.entropy_coef >= 0:
            agent_cfg.algorithm.entropy_coef = args_cli.entropy_coef
        if arena.ts.make_spec(task_over).critic_privileged:  # env 가 "critic" 그룹을 더함
            agent_cfg.obs_groups = {"actor": ["policy"], "critic": ["policy", "critic"]}
        if sym_settings:
            # 좌우 거울: 원본 뒤에 거울 사본 (symmetry.augment 는 env.unwrapped.spec 을 읽음)
            import symmetry
            from isaaclab_rl.rsl_rl import RslRlSymmetryCfg

            agent_cfg.algorithm.symmetry_cfg = RslRlSymmetryCfg(
                data_augmentation_func=symmetry.augment, **sym_settings
            )
        if caps_settings:
            # CAPS: 행동 평균의 매끄러움 손실을 더하는 PPO 하위 클래스 (계수가 0 이면 PPO 그대로)
            for key, value in caps_settings.items():
                setattr(agent_cfg.algorithm, key, value)
        if imitate:
            agent_cfg.algorithm.class_name = run_config.IMITATE_CLASS_NAME
            agent_cfg.algorithm.learning_rate = run_config.IMITATE_LR
        if residual:
            agent_cfg.algorithm.class_name = run_config.RESIDUAL_CLASS_NAME
        agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, check_rsl_rl_version())
        env_cfg.metrics_every = agent_cfg.num_steps_per_env
        # 설정 스냅샷: 학습 전에 써서 중간에 멈춘 실행도 무엇으로 돌았는지 남는다
        config = run_config.build(
            argv=sys.argv,
            sets=args_cli.set,
            num_envs=args_cli.num_envs,
            max_iterations=args_cli.max_iterations,
            seed=args_cli.seed,
            init=args_cli.init,
            resume=args_cli.resume,
            init_std=args_cli.init_std,
            symmetry=args_cli.symmetry,
            mirror_loss_coeff=args_cli.mirror_loss_coeff,
            caps_temporal=caps[0],
            caps_spatial=caps[1],
            caps_sigma=caps[2],
            imitate_band=args_cli.imitate_band,
            imitate_huber=args_cli.imitate_huber,
            imitate_table=args_cli.imitate_table,
            task_spec=arena.ts.make_spec(task_over),
            arena_spec=arena.make_arena_spec(arena_over),
            agent=agent_cfg.to_dict() if hasattr(agent_cfg, "to_dict") else dict(agent_cfg),
        )
        config_sha = run_config.write(os.path.join(out, "run_config.json"), config)

        t0 = time.time()
        env = sae.StoreArenaEnv(env_cfg)
        t_env = time.time() - t0
        routes = env.routes
        if band:
            env.set_person_band(*band)
        env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
        runner = create_rsl_rl_runner(env, agent_cfg, log_dir=out)
        if args_cli.resume:
            runner.load(args_cli.resume)
        elif args_cli.init:
            no_opt = {"actor": True, "critic": True, "optimizer": False, "iteration": True}
            runner.load(args_cli.init, load_cfg=no_opt)
            if max(init_std) > 0:
                # 탐색 되살리기: 수렴한 체크포인트의 줄어든 행동 std 를 다시 키운다
                dist = runner.alg.get_policy().distribution
                old_std = dist.std_param.detach().cpu().tolist()
                with torch.no_grad():
                    for k, value in enumerate(init_std):
                        if value > 0:
                            dist.std_param[k] = value
                print(
                    f"[ARENA] action std reset {old_std} -> {dist.std_param.detach().cpu().tolist()}"
                )
        if imitate:
            runner.alg.start(env.unwrapped, args_cli.max_iterations, args_cli.imitate_huber, args_cli.imitate_table)
        if residual:
            runner.alg.start(env.unwrapped, run_config.RESIDUAL_BURN_IN)
        t1 = time.time()
        runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)
        gpu = "cuda" in str(env.unwrapped.device)
        if gpu:
            torch.cuda.synchronize()
        t_learn = time.time() - t1
        steps = agent_cfg.max_iterations * agent_cfg.num_steps_per_env * args_cli.num_envs
        info = {
            "num_envs": args_cli.num_envs,
            "max_iterations": agent_cfg.max_iterations,
            "num_steps_per_env": agent_cfg.num_steps_per_env,
            "seed": args_cli.seed,
            "resume": args_cli.resume,
            "init": args_cli.init,
            "init_std": list(init_std),
            "symmetry": args_cli.symmetry,
            "caps": run_config.caps_record(*caps),
            "imitate_band": dataclasses.asdict(band[1]) if band else None,
            "imitate_huber": args_cli.imitate_huber,
            "imitate_table": args_cli.imitate_table,
            "imitation_log": runner.alg.log if imitate else None,
            "residual_log": runner.alg.log if residual else None,
            "residual_stats": env.unwrapped.person_table.stats.tolist() if residual else None,
            "run_config_sha256": config_sha,
            "spec_overrides": task_over,
            "arena_overrides": arena_over,
            "routes": routes.count,
            "env_build_s": round(t_env, 1),
            "learn_s": round(t_learn, 1),
            "env_steps": steps,
            "env_steps_per_s_incl_update": round(steps / t_learn, 0),
            "cuda_max_mem_alloc_MB": round(torch.cuda.max_memory_allocated() / 2**20, 1) if gpu else None,
            # S+ 학습 섞기 (mover_splus_prob): [S+ 자리 있는 리셋, 쓸 수 있는 리셋, 켠 리셋, 모든 리셋]
            "splus_counts": env.unwrapped.splus_counts.tolist(),
        }
        with open(os.path.join(out, "run.json"), "w", encoding="utf-8") as f:
            json.dump(info, f, indent=1)
        print("[ARENA] run info:", json.dumps(info))
        env.close()


if __name__ == "__main__":
    main()
