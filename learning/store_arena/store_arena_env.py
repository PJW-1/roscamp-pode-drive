"""Isaac Lab(Newton) 매장 아레나: goal-reach env 에 플릿 맵의 벽과 선반을 더한다.

박스는 env 생성 때 arena_spec.arena_boxes 로 만들어 모든 env 에 복제된다. 에피소드마다 경로 하나
(route_spec.build_routes)를 달리며, 관측 목표는 경로상 lookahead_m 앞 점이다.
장애물/mover/로봇은 kinematic 박스로 리셋이나 제어 스텝마다 옮기고, 안 쓰는 것은 남쪽 벽 뒤에 둔다.
"""

from __future__ import annotations

import hashlib
import os
import sys

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.utils import configclass
from isaaclab_physx.sim.schemas import PhysxRigidBodyCfg

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))

import arena_spec as arena  # noqa: E402
import cleaner_spec as cln  # noqa: E402
import crossing_eval as cev  # noqa: E402
import encounter as enc  # noqa: E402
import escape_env as ese  # noqa: E402
import ghost_spec as gh  # noqa: E402
import mover_spec as ms  # noqa: E402
import numpy as np  # noqa: E402
import robot_spec as rbs  # noqa: E402
import route_spec as rs  # noqa: E402
import scenario_spec as scn  # noqa: E402
import social_reward as sr  # noqa: E402
import task_spec as ts  # noqa: E402
import torch  # noqa: E402
import vision_sim as vsim  # noqa: E402
import clean_routes  # noqa: E402
import person_band as pb  # noqa: E402
import person_pilot  # noqa: E402
import person_residual  # noqa: E402
import person_memory as pmem  # noqa: E402
import person_rule as pr  # noqa: E402
import person_velocity_torch as pvt  # noqa: E402
from goal_reach_env import GoalReachEnv, GoalReachEnvCfg  # noqa: E402

COLORS = {
    "wall": (0.55, 0.55, 0.6),
    "shelf": (0.75, 0.55, 0.3),
    "obstacle": (0.2, 0.45, 0.8),
    "mover": (0.85, 0.2, 0.25),
    "robot": (0.2, 0.7, 0.35),
}
# 충돌 원인 분류 (충돌 스텝에서 가장 가까운 것)
HIT_KINDS = ("wall_shelf", "box", "mover", "robot")
LIFT_M = 0.002  # 장애물 박스를 바닥에서 띄우는 높이 [m] (바닥 접촉 방지)


def box_asset_cfg(box: arena.Box) -> AssetBaseCfg:
    """각 env 안 맵 좌표의 정적 박스 콜라이더."""
    sx, sy = box.x1 - box.x0, box.y1 - box.y0
    return AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/arena_" + box.name,
        spawn=sim_utils.CuboidCfg(
            size=(sx, sy, box.height_m),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=COLORS[box.kind]),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=(box.x0 + 0.5 * sx, box.y0 + 0.5 * sy, 0.5 * box.height_m)
        ),
    )


def add_arena(scene_cfg, boxes: list[arena.Box]) -> None:
    """박스마다 씬 항목을 추가한다."""
    for box in boxes:
        setattr(scene_cfg, "arena_" + box.name, box_asset_cfg(box))


def park_xy(k: int) -> tuple[float, float]:
    """안 쓰는 장애물 슬롯 k 의 대기 위치: 남쪽 벽 뒤."""
    return (0.3 + 0.5 * k, -0.4)


def obstacle_cfg(k: int, side: float, height: float) -> RigidObjectCfg:
    """장애물 슬롯 k: 리셋 때 옮기는 kinematic 정사각 박스."""
    x, y = park_xy(k)
    return RigidObjectCfg(
        prim_path=f"{{ENV_REGEX_NS}}/obstacle_{k}",
        spawn=sim_utils.CuboidCfg(
            size=(side, side, height),
            rigid_props=[
                sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
                PhysxRigidBodyCfg(disable_gravity=True),
            ],
            mass_props=sim_utils.MassCfg(mass=10.0),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=COLORS["obstacle"]),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(x, y, 0.5 * height + LIFT_M)),
    )


def mover_park_xy(i: int) -> tuple[float, float]:
    """비활성 mover 의 대기 위치."""
    return (1.6 + 0.3 * i, -0.4)


def mover_cfg(i: int, shape: ms.MoverShape) -> RigidObjectCfg:
    """mover i: 제어 스텝마다 옮기는 kinematic 원기둥 또는 박스."""
    common = dict(
        rigid_props=[
            sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
            PhysxRigidBodyCfg(disable_gravity=True),
        ],
        mass_props=sim_utils.MassCfg(mass=10.0),
        collision_props=sim_utils.UsdPhysicsCollisionCfg(),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=COLORS["mover"]),
    )
    if shape.kind == "cylinder":
        spawn = sim_utils.CylinderCfg(radius=shape.size[0], height=shape.height, **common)
    else:
        spawn = sim_utils.CuboidCfg(size=shape.size, **common)
    x, y = mover_park_xy(i)
    return RigidObjectCfg(
        prim_path=f"{{ENV_REGEX_NS}}/mover_{shape.name}",
        spawn=spawn,
        init_state=RigidObjectCfg.InitialStateCfg(pos=(x, y, 0.5 * shape.height + LIFT_M)),
    )


def robot_park_xy(k: int) -> tuple[float, float]:
    """비활성 스크립트 로봇의 대기 위치."""
    return (0.3 + 0.5 * k, -0.9)


def robot_cfg(k: int) -> RigidObjectCfg:
    """스크립트 플릿 로봇 k: 스텝마다 옮기는 kinematic Pode 크기 박스."""
    sx, sy, sz = rbs.ROBOT.size
    x, y = robot_park_xy(k)
    return RigidObjectCfg(
        prim_path=f"{{ENV_REGEX_NS}}/fleet_robot_{k}",
        spawn=sim_utils.CuboidCfg(
            size=(sx, sy, sz),
            rigid_props=[
                sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
                PhysxRigidBodyCfg(disable_gravity=True),
            ],
            mass_props=sim_utils.MassCfg(mass=10.0),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=COLORS["robot"]),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(x, y, 0.5 * sz + LIFT_M)),
    )


@configclass
class StoreArenaEnvCfg(GoalReachEnvCfg):
    # 덮어쓸 ArenaSpec 필드 (arena_spec.split_overrides)
    arena_overrides: dict = {}


class StoreArenaEnv(ese.StuckStartMixin, GoalReachEnv):
    cfg: StoreArenaEnvCfg

    def __init__(self, cfg: StoreArenaEnvCfg, render_mode: str | None = None, **kwargs):
        a = self.arena = arena.make_arena_spec(cfg.arena_overrides)
        self.boxes = arena.arena_boxes(a)
        add_arena(cfg.scene, self.boxes)
        static = np.array([(b.x0, b.y0, b.x1, b.y1) for b in self.boxes])
        site = arena.load_site(a)
        if a.ego_cleaner not in (0, 1, 2):
            raise ValueError("ego_cleaner is 0, 1 or 2")
        r = clean_routes.build(a, site) if a.ego_cleaner else None
        if a.ego_cleaner != 1:
            carry = rs.build_routes(a, site, static)
            r = clean_routes.join(carry, r) if r is not None else carry
        self.routes = r
        self.routes_bounds = site.bounds()
        for k, side in enumerate(r.obstacle_sizes):
            setattr(cfg.scene, f"obstacle_{k}", obstacle_cfg(k, side, a.obstacle_height_m))
        for i, shape in enumerate(ms.MOVERS):
            setattr(cfg.scene, f"mover_{shape.name}", mover_cfg(i, shape))
        for k in range(int(a.robot_max)):
            setattr(cfg.scene, f"fleet_robot_{k}", robot_cfg(k))
        self.graph = rbs.node_graph(site)
        cfg.scene.env_spacing = a.env_spacing
        spec = ts.make_spec(cfg.spec_overrides)
        # 에피소드별 최고속도 (speed_cap_range): 시간은 가장 느린 상한에 맞춰 늘리고 env 마다 자기
        # 상한 길이(ep_limit)에서 끝남
        lo, hi = spec.speed_cap_range
        self.cap_varies = lo != hi
        self.cap_active = self.cap_varies or lo != ts.NAV_SPEED_MPS  # 아니면 ppo_k 규칙 그대로
        cfg.episode_length_s = a.episode_s * ts.NAV_SPEED_MPS / min(spec.speed_cap_range)
        # 크리틱 전용 항목: 움직이는 물체, 이어서 스크립트 로봇 칸 (task_spec.privileged_block)
        self.n_priv = len(ms.MOVERS) + int(a.robot_max)
        cfg.state_space = ts.PRIV_PER_OBJECT * self.n_priv if spec.critic_privileged else 0
        self._routes_ready = False
        super().__init__(cfg, render_mode, **kwargs)
        print(f"[ARENA] {a}")
        for b in self.boxes:
            print(
                f"[ARENA] {b.name}: x {b.x0:.3f}..{b.x1:.3f} y {b.y0:.3f}..{b.y1:.3f} "
                f"h {b.height_m:.2f}"
            )
        print(
            f"[ARENA] routes {r.count} = {len(r.pairs)} pairs x {r.layouts} layouts, nodes "
            f"{r.node_names}, path length {r.total.min():.2f}..{r.total.max():.2f} m"
        )
        dev, n = self.device, self.num_envs
        f32 = dict(device=dev, dtype=torch.float32)
        ends = np.array([r.start_goal(i) for i in range(r.count)])  # (R, 2, 2)
        self.r_path = torch.as_tensor(r.path, **f32)
        self.r_cum = torch.as_tensor(r.cum, **f32)
        self.r_npts = torch.as_tensor(r.npts, device=dev)
        self.r_start = torch.as_tensor(ends[:, 0], **f32)
        self.r_goal = torch.as_tensor(ends[:, 1], **f32)
        park = torch.tensor([park_xy(k) for k in range(len(r.obstacle_sizes))], **f32)
        box_xy = torch.as_tensor(r.obstacle_xy, **f32)
        self.r_obstacle = torch.where(box_xy.isnan(), park.expand_as(box_xy), box_xy)
        self.obstacles = [self.scene[f"obstacle_{k}"] for k in range(len(r.obstacle_sizes))]
        self.r_clean = torch.as_tensor(clean_routes.is_clean(r), device=dev)  # (R,) 청소 토막
        self.route = torch.zeros(n, dtype=torch.long, device=dev)
        self.prog = torch.zeros(n, dtype=torch.long, device=dev)
        self.la_dist = torch.zeros(n, device=dev)
        self.la_ang = torch.zeros(n, device=dev)
        self.d_goal = torch.zeros(n, device=dev)
        # mover: env 와 mover 마다 구간, 리셋 후 시간, 로봇 중심과 mover 표면의 최소 간격
        self.static_rects = torch.as_tensor(static, **f32)
        self.mover_objs = [self.scene[f"mover_{m.name}"] for m in ms.MOVERS]
        self.mover_legs = [
            {
                "a": torch.zeros(n, 2, **f32),
                "b": torch.zeros(n, 2, **f32),
                "speed": torch.zeros(n, **f32),
                "pause": torch.zeros(n, **f32),
                "phase": torch.zeros(n, **f32),
                "active": torch.zeros(n, dtype=torch.bool, device=dev),
                "cross": torch.zeros(n, dtype=torch.bool, device=dev),
                "cross_path": torch.zeros(n, dtype=torch.bool, device=dev),
            }
            for _ in ms.MOVERS
        ]
        # 건넘 구간 (mover_cross_prob): 선반 틈, 에피소드별 건넘 / 건넘이 경로를 덮음
        shelf_rects = [(b.x0, b.y0, b.x1, b.y1) for b in self.boxes if b.kind == "shelf"]
        self.mover_openings = ms.find_openings(shelf_rects, self.routes_bounds).to(dev)
        self.last_ep_cross = torch.zeros(n, 2, dtype=torch.bool, device=dev)
        # 로봇에 맞춘 건넘 S+ (mover_splus_prob): 경로별 자리, env 별 켬 / 출발 거리 d / 아직 기다림
        if a.mover_splus_only and (a.mover_splus_prob != 1.0 or a.robot_scenario or a.ghost_pairs):
            raise ValueError("mover_splus_only needs mover_splus_prob=1, no robot_scenario, no ghost")
        if a.mover_splus_only and not ms.kind_on(a, ms.MOVERS[0]):
            raise ValueError("mover_splus_only needs the person in mover_kinds")
        if a.mover_along_prob > 0 and not a.mover_splus_only:
            raise ValueError("mover_along_prob needs mover_splus_only=1")
        self.along = self._new_along = None  # 마주 걸어오는 사람 (mover_along_prob): 경로별 자리, env 별 켬 / 처음 호장 / 치우친 거리
        self.along_on = torch.zeros(n, dtype=torch.bool, device=dev)
        self.along_from, self.along_side = torch.zeros(n, **f32), torch.zeros(n, **f32)
        self.splus = None
        if a.mover_splus_prob > 0:
            sizes = torch.tensor(r.obstacle_sizes, **f32)
            half = 0.5 * sizes[None, :, None]
            rects = torch.cat(
                (
                    self.static_rects.expand(r.count, -1, -1),
                    torch.cat((self.r_obstacle - half, self.r_obstacle + half), -1),
                ),
                1,
            )
            self.splus = ms.splus_routes(
                self.r_path, self.r_cum, self.r_npts, self.mover_openings, rects,
                tuple(float(v) for v in self.routes_bounds), self.r_start, self.r_goal,
                ms.MOVERS[0].radius, a,
            )
            print(f"[ARENA] S+ routes {int(self.splus['ok'].sum())} of {r.count}")
            if a.mover_along_prob > 0:
                self.along = ms.along_table(self.r_path, self.r_cum, self.r_npts, rects, ms.MOVERS[0].radius)
                print(f"[ARENA] along routes {int(self.along['ok'].sum())} of {r.count}")
        self.splus_on = torch.zeros(n, dtype=torch.bool, device=dev)
        self.splus_wait = torch.zeros(n, dtype=torch.bool, device=dev)
        self.splus_d = torch.zeros(n, **f32)
        self._new_splus_d = None
        self.mover_park = torch.tensor([mover_park_xy(i) for i in range(len(ms.MOVERS))], **f32)
        self.mover_t = torch.zeros(len(ms.MOVERS), n, **f32)  # mover 별 시계
        self.mover_held = torch.zeros(len(ms.MOVERS), n, dtype=torch.bool, device=dev)  # 대기 중
        self.mover_wait = torch.zeros(len(ms.MOVERS), n, **f32)  # 기다린 시간 [s]
        # mover 별 양보 거리
        self.mover_yield = torch.full((len(ms.MOVERS), n), float(a.mover_yield_m), **f32)
        # 벽 스침과 코너 시작
        self.wall_clear = torch.full((n,), float("inf"), **f32)
        self.graze_only = torch.zeros(n, dtype=torch.bool, device=dev)
        self.r_corner = torch.nonzero(
            arena.near_wall_starts(self.r_start, self.static_rects, a.corner_start_m)
        )[:, 0]
        self.corner_start = torch.zeros(n, dtype=torch.bool, device=dev)
        self.last_ep_corner = torch.zeros(n, dtype=torch.bool, device=dev)
        self._new_corner = torch.zeros(n, dtype=torch.bool, device=dev)
        # 인계 시작 (handover_start_prob): handover_nodes 에서 나가는 경로, env 별 초기 w
        names = set(a.handover_nodes.split(","))
        starts = [r.node_names[r.pairs[i // r.layouts][0]] for i in range(r.count)]
        self.r_handover = torch.tensor(
            [i for i, s_ in enumerate(starts) if s_ in names], device=dev, dtype=torch.long
        )
        self.handover_start = torch.zeros(n, dtype=torch.bool, device=dev)
        self.last_ep_handover = torch.zeros(n, dtype=torch.bool, device=dev)
        self._new_handover = torch.zeros(n, dtype=torch.bool, device=dev)
        self._new_w0 = torch.zeros(n, **f32)
        self.mover_gap = torch.full((n,), float("inf"), **f32)
        self.last_ep_mover_gap = torch.full((n,), float("inf"), **f32)
        # 스크립트 플릿 로봇
        g = self.graph
        self.g_t = rbs.graph_tensors(g, dev)
        # 예약 규칙용: 우리 경로가 그래프 노드 robot_reserve_m 이내를 지나는 호장 (inf: 안 지남)
        d = np.linalg.norm(r.path[:, :, None] - g.xy[None, None], axis=-1)  # (R, L, K)
        d[np.arange(r.path.shape[1])[None, :] >= r.npts[:, None]] = np.inf
        near = d.min(1) < a.robot_reserve_m
        node_arc = np.take_along_axis(r.cum, d.argmin(1), 1)  # (R, K)
        self.r_node_arc = torch.as_tensor(np.where(near, node_arc, np.inf), **f32)
        gi = {name: i for i, name in enumerate(g.names)}
        # 경로별 시작/목표 노드의 그래프 인덱스 (-1: 그래프 노드 아님)
        self.r_sg_node = torch.tensor(
            [[gi.get(r.node_names[s], -1), gi.get(r.node_names[e], -1)] for s, e in r.pairs],
            device=dev,
        ).repeat_interleave(r.layouts, 0)  # (R, 2)
        nk = int(a.robot_max)
        # 평가 시나리오 후보 (robot_scenario): 경로, 로봇 0 그래프 경로와 출발 호장
        self.scen_names = scn.scenario_names(a.robot_scenario)
        self.scen = None
        shelves = np.array([(b.x0, b.y0, b.x1, b.y1) for b in self.boxes if b.kind == "shelf"])
        if self.scen_names:
            if nk < 1 or a.robot_headon:
                raise ValueError("robot_scenario needs robot_max >= 1 and robot_headon=0")
            built = [scn.build_scenario(k_, r, g, static, shelves) for k_ in self.scen_names]
            for sc in built:
                print(f"[ARENA] scenario {sc.name}: {sc.count} candidates, "
                      f"{len(set(sc.route.tolist()))} start/goal pairs")
            self.scen = scn.pack(built, dev)
        self.scen_pick = torch.full((n,), -1, dtype=torch.long, device=dev)  # 후보 행, -1 없음
        self.last_ep_scen = torch.full((n,), -1, dtype=torch.long, device=dev)
        self._new_scen = torch.full((n,), -1, dtype=torch.long, device=dev)
        # 자기 대국 (ghost_pairs): 로봇 칸 0 이 짝 env 학습 로봇의 자세
        self.ghost = bool(a.ghost_pairs)
        if self.ghost:
            if nk < 1 or n % 2 or self.scen_names or a.robot_headon:
                raise ValueError(
                    "ghost_pairs needs robot_max >= 1, an even num_envs, no robot_scenario and "
                    "robot_headon=0"
                )
            scp = np.concatenate(
                [scn.build_pair_scenario(k_, r, static, shelves) for k_ in ("tee", "entry")]
            )
            self.ghost_tab = gh.pair_tables(r, scn.START_SEP_M, scp, dev)
            print(f"[ARENA] ghost pairs: {len(scp)} paired tee/entry scenarios")
        self.ghost_xy = torch.zeros(n, 2, **f32)
        self.ghost_yaw = torch.zeros(n, **f32)
        self.ghost_kind = torch.full((n,), -1, dtype=torch.long, device=dev)  # ghost_spec.KINDS
        self.last_ep_ghost_kind = torch.full((n,), -1, dtype=torch.long, device=dev)
        self.ghost_hit_by = torch.zeros(n, dtype=torch.bool, device=dev)  # 짝이 ghost 와 부딪혀 끝남
        self.start_yaw = torch.zeros(n, **f32)
        self._new_gkind = torch.full((n,), -1, dtype=torch.long, device=dev)
        self._new_gprio = torch.zeros(n, dtype=torch.bool, device=dev)
        self._reset_ids = torch.arange(n, device=dev)
        self.robot_objs = [self.scene[f"fleet_robot_{k}"] for k in range(nk)]
        self.robot_park = torch.tensor([robot_park_xy(k) for k in range(nk)], **f32)
        lay = rbs.chain_route(
            self.g_t,
            torch.zeros(n, int(a.robot_routes) + 1, dtype=torch.long, device=dev),
            torch.ones(n, device=dev),
            torch.zeros(n, int(a.robot_routes), device=dev),
        )
        self.robot_routes = [{k_: v.clone() for k_, v in lay.items()} for _ in range(nk)]
        self._cleaner_init(nk, lay, site)
        self.robot_active = torch.zeros(nk, n, dtype=torch.bool, device=dev)
        self.robot_t = torch.zeros(nk, n, **f32)
        self.robot_wait = torch.zeros(nk, n, **f32)
        self.robot_back = torch.zeros(nk, n, **f32)
        self.robot_priority = torch.zeros(nk, n, dtype=torch.bool, device=dev)
        self.robot_gap_min = torch.full((n,), float("inf"), **f32)
        self.last_ep_robot_gap = torch.full((n,), float("inf"), **f32)
        self.hit_kind = torch.zeros(n, dtype=torch.long, device=dev)
        self.last_ep_hit_kind = torch.zeros(n, dtype=torch.long, device=dev)
        # 레시피 블록 상태: 에피소드 최고속도·시간 한도, 직전 목표, w 부호 반전, lidar_history
        # 프레임, 직전 스텝 로봇 위치
        # w 반전 벌점은 목표에, nav_bench 지표는 명령에 매김
        s = self.spec
        self.v_cap = torch.full((n,), float(min(s.speed_cap_range)), **f32)
        self.ep_limit = torch.full((n,), self.max_episode_length, device=dev, dtype=torch.long)
        self.target = torch.zeros(n, 2, **f32)
        self.prev_target = torch.zeros(n, 2, **f32)
        self.target_sign = torch.zeros(n, **f32)
        self.target_flipped = torch.zeros(n, dtype=torch.bool, device=dev)
        self.cmd_sign = torch.zeros(n, **f32)
        self.cmd_flips = torch.zeros(n, **f32)
        self.last_ep_cmd_flips = torch.zeros(n, **f32)
        self.last_ep_cap = torch.zeros(n, **f32)
        hist = max(s.lidar_frames - 1, 0) * s.lidar_stride_steps + 1
        self.lid_buf = torch.zeros(n, hist, s.lidar_sectors, **f32)
        self.lid_fresh = torch.ones(n, dtype=torch.bool, device=dev)
        self.robot_prev_xy = torch.zeros(n, nk, 2, **f32)
        # 만남 지표 (encounter): 스텝마다 로봇별 몸체 간격과 속력
        self.enc = enc.new_state(n, nk, dev)
        self.last_ep_enc = enc.snapshot(self.enc, slice(None))
        self.robot_clear = torch.full((n, nk), float("inf"), **f32)
        self.robot_last_xy = torch.zeros(n, nk, 2, **f32)  # 직전 _get_dones 의 로봇 위치
        self.robot_speed = torch.zeros(n, nk, **f32)
        # 움직이는 것 근처 보상 (social_reward): 몸체 간격, 이번 스텝 전 위치
        self.dyn_clear = torch.full((n,), float("inf"), **f32)
        self.robot_step_prev = torch.zeros(n, nk, 2, **f32)
        self.our_last_xy = torch.zeros(n, 2, **f32)
        self.our_step_prev = torch.zeros(n, 2, **f32)
        self.our_speed = torch.zeros(n, **f32)
        # 사람 항 (arena w_person_collision, person_near_m): 몸체-사람 간격
        self.person_clear = torch.full((n,), float("inf"), **f32)
        # S+ 학습 섞기 집계: [S+ 경로 자리가 있는 리셋, 쓸 수 있는 리셋, 켠 리셋, 모든 리셋] (run.json)
        self.splus_counts = torch.zeros(4, dtype=torch.long, device=dev)
        self.last_ep_splus = torch.zeros(n, dtype=torch.bool, device=dev)
        self.last_ep_splus_d = torch.zeros(n, **f32)
        self.last_ep_splus_wait = torch.zeros(n, dtype=torch.bool, device=dev)  # 사람이 끝까지 출발 안 함
        # 비전 목표 블록 V (vision_obs): 자기 난수 생성기를 쓰는 잡음 모델이라 전역 난수 (장면) 가 그대로
        self.r_obstacle_on = torch.as_tensor(~np.isnan(r.obstacle_xy[..., 0]), device=dev)
        self.vision = None
        if s.vision_obs:
            k = len(ms.MOVERS) + nk + len(r.obstacle_sizes)
            seed = int(self.cfg.seed or 0) + vsim.SEED_OFFSET
            self.vision = vsim.VisionModel(n, k, self.step_dt, dev, seed)
            self.vision.reset(torch.arange(n, device=dev))
            self.vision_out = torch.zeros(n, ts.VISION_DIM, **f32)
        # 사람 속도 블록 (person_vel_obs): 비전 탐지로 계산, 난수를 쓰지 않음
        self.person_vel = None
        self.person_meter = None  # 채점 전용 (person_pilot.PersonMeter)
        self.person_fit = None  # 띠 규칙의 사람 위치 · 속도 (set_person_band vision)
        if s.person_vel_obs:
            self.person_vel = pvt.PersonVelocityBatch(n, self.step_dt, self.vision.slots, dev)
            self.person_vel_out = torch.zeros(n, ts.PERSON_VEL_DIM, **f32)
        self.person_mem = None  # 마지막으로 본 사람 블록 (person_mem_obs): 비전 탐지로 계산, 난수를 쓰지 않음
        if s.person_mem_obs:
            self.person_mem = pmem.PersonMemory(n, self.step_dt, self.vision.slots, dev)
            self.person_mem_out = torch.zeros(n, ts.PERSON_MEM_DIM, **f32)
        self._vision_due = True
        if a.person_residual:
            if not s.fusion_obs:
                raise ValueError("person_residual needs fusion_obs=1")
            self.person_table = person_residual.ResidualPilot(self, int(self.cfg.seed or 0))
        elif s.fusion_obs:  # 관측만: 표의 답은 적기만 하고 로봇은 정책대로 간다
            self.person_table = person_pilot.PersonPilot(self, "track", person_pilot.pt.TableCfg(), int(self.cfg.seed or 0), act=False)
        self._stuck_init(site, static)  # 막힘 시작 (escape_env): stuck_start_prob 0 이면 끔
        self._routes_ready = True

    def sample_start(self, n: int) -> tuple[torch.Tensor, torch.Tensor]:
        """무작위 경로의 시작 노드와 yaw 를 뽑는다 (_reset_idx 가 이어 씀)."""
        yaw = (2 * torch.rand(n, device=self.device) - 1) * torch.pi
        if not self._routes_ready:  # super().__init__ 안의 리셋: 고정 시작점, 경로 없음
            xy = torch.tensor((self.arena.start_x, self.arena.start_y), device=self.device)
            return xy.expand(n, 2).clone(), yaw
        self._new_route = torch.randint(0, self.routes.count, (n,), device=self.device)
        p = self.arena.corner_start_prob
        self._new_corner = torch.zeros(n, dtype=torch.bool, device=self.device)
        if p > 0 and len(self.r_corner):  # 아니면 난수를 안 뽑아 이전 아레나와 같게 유지
            self._new_corner = torch.rand(n, device=self.device) < p
            pick = self.r_corner[torch.randint(0, len(self.r_corner), (n,), device=self.device)]
            self._new_route = torch.where(self._new_corner, pick, self._new_route)
            jit = (2 * torch.rand(n, device=self.device) - 1) * self.arena.corner_yaw_jitter
            away = arena.away_heading(self.r_path[self._new_route], jit)
            yaw = torch.where(self._new_corner, away, yaw)
        q = self.arena.handover_start_prob
        self._new_handover = torch.zeros(n, dtype=torch.bool, device=self.device)
        self._new_w0 = torch.zeros(n, device=self.device)
        if q > 0 and len(self.r_handover):  # 아니면 뽑지 않음: 이전 아레나 그대로
            ho = torch.rand(n, device=self.device) < q
            pick = self.r_handover[torch.randint(0, len(self.r_handover), (n,), device=self.device)]
            self._new_route = torch.where(ho, pick, self._new_route)
            self._new_corner = self._new_corner & ~ho
            ho_yaw, w0 = arena.handover_start(
                arena.path_heading(self.r_path[self._new_route]),
                torch.rand(n, 4, device=self.device),
                self.arena,
            )
            yaw = torch.where(ho, ho_yaw, yaw)
            self._new_handover = ho
            self._new_w0 = torch.where(ho, w0, 0.0)
        if self.arena.ego_cleaner == 2 and not self.arena.mover_splus_only:
            meets = self.splus["ok"] & (self.splus["s_gap"] >= ms.SPLUS_TRIGGER_M[0])
            self._new_route, yaw, self._new_corner, self._new_handover, self._new_w0 = clean_routes.mix(
                self._new_route, yaw, self._new_corner, self._new_handover, self._new_w0, self.r_clean, meets,
                lambda r: arena.path_heading(self.r_path[r]), torch.rand(n, 6, device=self.device),
            )
        self._new_splus_d = None
        if self.arena.mover_splus_only:  # x_cross: d 를 먼저 뽑고 틈 앞 경로가 d 이상인 경로를 고름
            lo, hi = ms.SPLUS_TRIGGER_M
            d = lo + torch.rand(n, device=self.device) * (hi - lo)
            u = torch.rand(n, device=self.device)
            both = self.arena.ego_cleaner == 2
            lane = torch.rand(n, device=self.device) < clean_routes.SHARE if both else None

            def pick(draw):  # draw(고를 수 있는 경로) -> (경로, ...). 학습 섞음이면 lane 은 청소 토막, 나머지는 운반 경로에서
                if not both:
                    return draw(torch.ones_like(self.r_clean))
                return tuple(torch.where(lane, x, y) for x, y in zip(draw(self.r_clean), draw(~self.r_clean), strict=True))

            (self._new_route,) = pick(lambda may: (ms.splus_pick(self.splus["ok"] & may, self.splus["s_gap"], d, u),))
            if self.along is not None:
                on = torch.rand(n, device=self.device) < self.arena.mover_along_prob
                w = torch.rand(n, 18, device=self.device)
                route, start, side = pick(
                    lambda may: ms.along_draw(self.along, self.r_path, self.r_cum, self.r_npts, w[:, 0], w[:, 1], w[:, 2:], may)
                )
                self._new_route = torch.where(on, route, self._new_route)
                self._new_along = (on, start, side)
            self._new_splus_d = d
            yaw = arena.path_heading(self.r_path[self._new_route])
            self._new_corner = torch.zeros_like(self._new_corner)
            self._new_handover = torch.zeros_like(self._new_handover)
            self._new_w0 = torch.zeros_like(self._new_w0)
        if self.stuck is not None:  # 막힘 시작: 경로, yaw, 자세를 덮음 (escape_env)
            yaw = self._stuck_draw(n, yaw)
        self._new_scen = torch.full((n,), -1, dtype=torch.long, device=self.device)
        self._new_gkind = torch.full((n,), -1, dtype=torch.long, device=self.device)
        self._new_gprio = torch.zeros(n, dtype=torch.bool, device=self.device)
        if self.scen is not None:  # 평가 시나리오: 경로를 덮고 경로 쪽을 보며 시작
            self._new_scen = scn.sample(self.scen, n)
            self._new_route = self.scen["route"][self._new_scen]
            yaw = arena.path_heading(self.r_path[self._new_route])
            self._new_corner = torch.zeros_like(self._new_corner)
            self._new_handover = torch.zeros_like(self._new_handover)
            self._new_w0 = torch.zeros_like(self._new_w0)
        if self.ghost:
            yaw = self._pair_starts(n, yaw)
        self._new_yaw = yaw
        return self._stuck_start_xy(self.r_start[self._new_route]), yaw

    def _pair_starts(self, n: int, yaw: torch.Tensor) -> torch.Tensor:
        """짝 env 둘이 이번 리셋에 같이 있으면 경로를 함께 뽑는다 (ghost_spec.draw_pairs). 모두 배치 0.
        정면과 시나리오 짝은 경로 쪽을 보고 시작. 우선권은 짝에 하나만 (pair_priority). 반환은 새 yaw."""
        a, dev = self.arena, self.device
        ids = self._reset_ids
        lay = self.routes.layouts
        yaw = (2 * torch.rand(n, device=dev) - 1) * torch.pi  # 코너/인계 yaw 를 버리고 다시 임의
        self._new_route = (self._new_route // lay) * lay  # 짝 없이 리셋되는 env 도 박스 없음
        self._new_corner = torch.zeros_like(self._new_corner)
        self._new_handover = torch.zeros_like(self._new_handover)
        self._new_w0 = torch.zeros_like(self._new_w0)
        pos_of = torch.full((self.num_envs,), -1, dtype=torch.long, device=dev)
        pos_of[ids] = torch.arange(n, device=dev)
        even = ids[(ids % 2 == 0) & (pos_of[ids ^ 1] >= 0)]
        if len(even) == 0:
            return yaw
        ia, ib = pos_of[even], pos_of[even + 1]
        pa, pb, kind = gh.draw_pairs(
            self.ghost_tab, len(even), a.ghost_headon_prob, a.ghost_scenario_prob
        )
        self._new_route[ia], self._new_route[ib] = pa * lay, pb * lay
        self._new_gkind[ia], self._new_gkind[ib] = kind, kind
        qa, qb = gh.pair_priority(len(even), a.robot_priority_prob, device=dev)
        self._new_gprio[ia], self._new_gprio[ib] = qa, qb
        aimed = self._new_gkind > 0
        return torch.where(aimed, arena.path_heading(self.r_path[self._new_route]), yaw)

    def ghost_pose(self, xy, yaw) -> torch.Tensor:
        """짝 로봇 base_link 자세의 몸체 박스 중심 (ghost 박스는 이 점에 놓음)."""
        return arena.footprint_box(xy, yaw, self.arena.footprint_x, self.arena.footprint_y)[0]

    def _follow(self, ids, xy, yaw) -> None:
        """경로 진행, 남은 길이, lookahead 목표와 목표 거리를 갱신한다."""
        r = self.route[ids]
        self.prog[ids], self.d_now[ids], la = rs.follow(
            self.r_path[r],
            self.r_cum[r],
            self.r_npts[r],
            self.prog[ids],
            xy,
            self.arena.lookahead_m,
            int(self.arena.follow_window),
        )
        self.la_dist[ids], self.la_ang[ids] = ts.goal_in_robot_frame(xy, yaw, la)
        self.d_goal[ids] = (self.goal_xy[ids] - xy).norm(dim=-1)

    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = torch.arange(self.num_envs, device=self.device)
        if self._routes_ready:
            self.last_ep_cmd_flips[env_ids] = self.cmd_flips[env_ids]
            self.last_ep_cap[env_ids] = self.v_cap[env_ids]
            self.last_ep_mover_gap[env_ids] = self.mover_gap[env_ids]
            self.last_ep_robot_gap[env_ids] = self.robot_gap_min[env_ids]
            self.last_ep_hit_kind[env_ids] = self.hit_kind[env_ids]
            self.last_ep_corner[env_ids] = self.corner_start[env_ids]
            if self.person_band is not None:
                b = self.person_band
                row = torch.cat((b.state.float(), b.held_s[:, None], b.left[:, None]), -1)
                self.last_ep_band[env_ids] = row[env_ids]
            if self.person_meter is not None:
                self.person_meter.reset(env_ids)
            self.last_ep_handover[env_ids] = self.handover_start[env_ids]
            self.last_ep_scen[env_ids] = self.scen_pick[env_ids]
            self.last_ep_ghost_kind[env_ids] = self.ghost_kind[env_ids]
            self.last_ep_cross[env_ids] = cev.episode_flags(self.mover_legs, env_ids)
            self.last_ep_splus[env_ids] = self.splus_on[env_ids]
            self.last_ep_splus_d[env_ids] = self.splus_d[env_ids]
            self.last_ep_splus_wait[env_ids] = self.splus_wait[env_ids]
            for k_, v in enc.snapshot(self.enc, env_ids).items():
                self.last_ep_enc[k_][env_ids] = v
            self._reset_ids = env_ids  # sample_start 의 짝 뽑기용
            self._stuck_snapshot(env_ids)
        super()._reset_idx(env_ids)
        if not self._routes_ready:
            return
        self.corner_start[env_ids] = self._new_corner
        self.scen_pick[env_ids] = self._new_scen
        self.ghost_kind[env_ids] = self._new_gkind
        self.start_yaw[env_ids] = self._new_yaw
        enc.reset(self.enc, env_ids)
        self.handover_start[env_ids] = self._new_handover
        if self._new_handover.any():
            self._spin_up(env_ids, self._new_w0)
        s = self.spec
        if self.cap_varies:  # 아니면 뽑지 않음: 고정 상한 실행의 난수 순서 그대로
            self.v_cap[env_ids] = ts.sample_speed_cap(len(env_ids), self.device, s)
            if self.ghost:  # 짝은 같은 상한 (같은 시간 한도)
                odd = env_ids[(env_ids % 2 == 1) & torch.isin(env_ids - 1, env_ids)]
                self.v_cap[odd] = self.v_cap[odd - 1]
        if self.cap_active:
            cap = self.v_cap[env_ids]
            steps = torch.ceil(self.arena.episode_s * ts.NAV_SPEED_MPS / cap / self.step_dt)
            self.ep_limit[env_ids] = steps.long().clamp(max=self.max_episode_length)
        self.target[env_ids] = 0.0
        self.prev_target[env_ids] = 0.0
        self.target_sign[env_ids] = 0.0
        self.cmd_sign[env_ids] = 0.0
        self.cmd_flips[env_ids] = 0.0
        self.lid_fresh[env_ids] = True
        r = self._new_route
        self.route[env_ids] = r
        self.goal_xy[env_ids] = self.r_goal[r]
        self.prog[env_ids] = 0
        self._stuck_reset(env_ids)  # 막힘 시작은 붙인 경로 점에서 진행
        origins = self.scene.env_origins[env_ids]
        zero_vel = torch.zeros(len(env_ids), 6, device=self.device)
        for k, obj in enumerate(self.obstacles):
            pose = obj.data.default_root_pose.torch[env_ids].clone()
            pose[:, :2] = origins[:, :2] + self.r_obstacle[r, k]
            obj.write_root_pose_to_sim_index(root_pose=pose, env_ids=env_ids)
            obj.write_root_velocity_to_sim_index(root_velocity=zero_vel, env_ids=env_ids)
        self._follow(env_ids, self.start_xy[env_ids], self._new_yaw)
        self.d_prev[env_ids] = self.d_now[env_ids]
        self._sample_movers(env_ids, r)
        self._stuck_quiet_movers(env_ids)
        self.mover_t[:, env_ids] = 0.0
        self.mover_held[:, env_ids] = False
        self.mover_wait[:, env_ids] = 0.0
        a = self.arena
        if a.mover_yield_mix:
            n_ = len(env_ids)
            self.mover_yield[:, env_ids] = ms.mixed_yield(
                n_, len(ms.MOVERS), a.mover_yield_m, device=self.device
            )
        elif a.mover_noyield_prob > 0:  # 아니면 난수를 안 뽑아 4b/4c 와 같게 유지
            noyield = torch.rand(len(env_ids), device=self.device) < a.mover_noyield_prob
            self.mover_yield[:, env_ids] = torch.where(noyield, 0.0, a.mover_yield_m)
        if self.splus is not None:
            self._apply_splus(env_ids, r)
        self._write_movers(env_ids)
        self.mover_gap[env_ids] = self.mover_gaps(self.start_xy[env_ids], env_ids)  # t = 0
        self._sample_robots(env_ids, r)
        self._stuck_quiet_robots(env_ids)
        if self.ghost:  # 짝의 새 시작 자세 (짝이 같이 리셋되지 않았으면 지금 자세)
            pe = gh.partner(env_ids)
            both = torch.isin(pe, env_ids)
            xy_now, yaw_now = self.robot_pose()
            gxy = torch.where(both[:, None], self.start_xy[pe], xy_now[pe])
            gyaw = torch.where(both, self.start_yaw[pe], yaw_now[pe])
            self.ghost_xy[env_ids], self.ghost_yaw[env_ids] = self.ghost_pose(gxy, gyaw), gyaw
        self._write_robots(env_ids)
        self.robot_gap_min[env_ids] = self.robot_gaps(self.start_xy[env_ids], env_ids)
        for k, (pos, _, _) in enumerate(self.robot_state(env_ids)):
            self.robot_prev_xy[env_ids, k] = pos
            self.robot_last_xy[env_ids, k] = pos
        self.robot_speed[env_ids] = 0.0
        self.our_last_xy[env_ids] = self.start_xy[env_ids]
        if self.vision is not None:
            self.vision.reset(env_ids)
        if self.person_vel is not None:
            self.person_vel.reset(env_ids)
        if self.person_fit is not None:
            self.person_fit.reset(env_ids)
        if self.person_mem is not None:
            self.person_mem.reset(env_ids)
        self._vision_due = True

    def _spin_up(self, env_ids, w0) -> None:
        """env_ids 를 w0 (n,) rad/s 로 제자리 회전하며 시작: 몸 yaw 속도, 바퀴 속도, 변화율 제한
        명령을 맞춤."""
        vel = torch.zeros(len(env_ids), 6, device=self.device)
        vel[:, 5] = w0
        self.robot.write_root_velocity_to_sim_index(root_velocity=vel, env_ids=env_ids)
        cmd = torch.stack((torch.zeros_like(w0), w0), -1)
        jv = torch.zeros_like(self.robot.data.default_joint_pos.torch[env_ids])
        jv[:, self.wheel_ids] = ts.twist_to_wheels(cmd)
        self.robot.write_joint_velocity_to_sim_index(velocity=jv, env_ids=env_ids)
        self.cmd[env_ids] = cmd
        self.reset_cmd_response(env_ids)

    def _sample_robots(self, env_ids, r) -> None:
        """env_ids 의 로봇 경로: 0..robot_max 대, 우리 시작/목표와 다른 노드에서 출발/정지."""
        a, n, dev = self.arena, len(env_ids), self.device
        nk = len(self.robot_objs)
        if nk == 0:  # 난수를 안 뽑아 4b 아레나의 난수열 유지
            return
        count = torch.randint(int(a.robot_min), nk + 1, (n,), device=dev)
        banned = torch.zeros(n, len(self.graph.names), dtype=torch.bool, device=dev)
        sg = self.r_sg_node[r]
        for c in range(2):
            ok = sg[:, c] >= 0
            banned[ok.nonzero()[:, 0], sg[ok, c]] = True
        lo, hi = a.robot_speed_scale
        p0, p1 = a.robot_pause_s
        legs = int(a.robot_routes)
        ours = self.our_nodes(env_ids) if a.robot_reserve else None
        headon = bool(a.robot_headon) & (sg >= 0).all(-1)
        if a.robot_headon:
            count = torch.where(headon, count.clamp(min=1), count)
        scen = self._new_scen >= 0
        if self.scen is not None:
            count = torch.where(scen, count.clamp(min=1), count)
        count, clean = self._cleaner_pick(count)
        for k in range(nk):
            chain = rbs.sample_chains(self.g_t, n, legs, banned, start_banned=ours)
            if k == 0 and a.robot_headon:  # 우리 목표 -> 우리 시작, 이후 임의
                chain[headon, 0], chain[headon, 1] = sg[headon, 1], sg[headon, 0]
                if legs > 1:
                    again = headon & (chain[:, 2] == sg[:, 0])
                    chain[again, 2] = sg[again, 1]
            sc = self._new_scen.clamp(min=0)
            if k == 0 and self.scen is not None:  # 시나리오 그래프 경로 a -> b, 이후 임의
                ca, cb = self.scen["a"][sc], self.scen["b"][sc]
                chain[scen, 0], chain[scen, 1] = ca[scen], cb[scen]
                if legs > 1:
                    again = scen & (chain[:, 2] == cb)
                    chain[again, 2] = ca[again]
            speed = rbs.ROBOT.speed * (lo + torch.rand(n, device=dev) * (hi - lo))
            if k == 0 and self.scen is not None:  # 시나리오 로봇은 최고속도 (만남 시각 맞춤)
                speed = torch.where(scen, rbs.ROBOT.speed, speed)
            if self.cap_active:  # 스크립트 로봇은 에피소드 상한 x 자기 배율로 달림
                speed = speed * self.v_cap[env_ids] / ts.NAV_SPEED_MPS
            pause = p0 + torch.rand(n, legs, device=dev) * (p1 - p0)
            route = rbs.chain_route(self.g_t, chain, speed, pause)
            if clean is not None and k == nk - 1:  # 청소 로봇 칸: 뽑힌 env 는 청소 바퀴
                route = self._cleaner_route(env_ids, route, clean)
            for key, v in route.items():
                self.robot_routes[k][key][env_ids] = v
            banned[torch.arange(n, device=dev), chain[:, 0]] = True
            self.robot_active[k, env_ids] = k < count
            self.robot_t[k, env_ids] = 0.0
            if k == 0 and self.scen is not None:  # 호장 s0 에서 출발, 다른 로봇은 그 근처 노드 제외
                t0 = self.scen["s0"][sc] / speed
                self.robot_t[0, env_ids] = torch.where(scen, t0, 0.0)
                p0_, _, _ = rbs.robot_pose(route, self.robot_t[0, env_ids])
                near = (self.g_t["xy"][None] - p0_[:, None]).norm(dim=-1) < scn.START_SEP_M
                banned = banned | (near & scen[:, None])
            self.robot_wait[k, env_ids] = 0.0
            self.robot_back[k, env_ids] = 0.0
            if a.robot_priority_prob > 0:  # 아니면 난수를 안 뽑아 이전 실행과 같게 유지
                self.robot_priority[k, env_ids] = torch.rand(n, device=dev) < a.robot_priority_prob
        if clean is not None:
            self._cleaner_reset(env_ids, count, clean)
        if self.ghost:  # 칸 0 은 늘 ghost
            self.robot_active[0, env_ids] = True
            self.robot_priority[0, env_ids] = self._new_gprio

    # ---- 청소 로봇 칸 (robot_cleaner_prob, cleaner_spec): 마지막 로봇 칸이 청소 줄 바퀴 ----
    def _cleaner_init(self, nk: int, lay: dict, site) -> None:
        """청소 바퀴 표를 만들고 마지막 칸 경로 저장소를 그 길이로 늘림. 꺼지면 아무것도 안 바꿈."""
        a, dev = self.arena, self.device
        if not 0 <= a.robot_min <= a.robot_max:
            raise ValueError("robot_min must be in 0..robot_max")
        self.cleaner = None
        self.cleaner_on = torch.zeros(self.num_envs, dtype=torch.bool, device=dev)
        if a.robot_cleaner_prob <= 0:
            return
        if nk < 1 + int(bool(a.robot_headon or self.scen_names or self.ghost)):
            raise ValueError(
                "robot_cleaner_prob needs robot_max >= 1 (>= 2 with robot_headon, robot_scenario "
                "or ghost_pairs: slot 0 is theirs, the cleaner is the last slot)"
            )
        lap = cln.clean_lap(site)
        lo, hi = self.spec.speed_cap_range
        travel = self.cfg.episode_length_s * cln.SPEED_MPS * hi / ts.NAV_SPEED_MPS
        table = cln.lap_table(lap, cln.laps_needed(lap, travel))
        self.cleaner = {"lap": lap, "table": table, "speed": torch.zeros(self.num_envs, device=dev)}
        v = max(lay["pts"].shape[1], table["pts"].shape[0])
        self.robot_routes[-1] = cln.pad_route(self.robot_routes[-1], v)
        print(
            f"[ARENA] cleaner slot {nk - 1}: {len(lap.rows)} rows, lap {lap.length:.2f} m "
            f"({lap.length / cln.SPEED_MPS:.1f} s at {cln.SPEED_MPS} m/s), {v} route vertices"
        )

    def _cleaner_pick(self, count):
        """청소 env (n,) 를 뽑고 그 env 의 로봇 수를 맞춤. 꺼지면 난수 없이 (count, None)."""
        a = self.arena
        if self.cleaner is None:
            return count, None
        clean = torch.rand(len(count), device=self.device) < a.robot_cleaner_prob
        need = 1 + int(bool(a.robot_headon or self.scen is not None or self.ghost))
        return torch.where(clean, count.clamp(min=need), count), clean

    def _cleaner_route(self, env_ids, route, clean):
        """마지막 칸 그래프 경로에 청소 env 만 청소 바퀴를 넣음 (0.12 m/s x 상한 배율)."""
        speed = torch.full((len(env_ids),), cln.SPEED_MPS, device=self.device)
        if self.cap_active:
            speed = speed * self.v_cap[env_ids] / ts.NAV_SPEED_MPS
        self.cleaner["speed"][env_ids] = speed
        return cln.mix_route(route, cln.lap_route(self.cleaner["table"], speed), clean)

    def _cleaner_reset(self, env_ids, count, clean) -> None:
        """활성 칸, 바퀴 위 무작위 출발 시각 (우리 시작과 운반 로봇에서 떨어짐), 우선권 없음."""
        nk, n = len(self.robot_objs), len(env_ids)
        act = cln.cleaner_active(count, clean, nk)
        self.robot_active[:, env_ids] = act
        route = {key: v[env_ids] for key, v in self.robot_routes[-1].items()}
        lap_s = self.cleaner["lap"].length / self.cleaner["speed"][env_ids]
        u = torch.rand(n, 8, device=self.device)
        avoid, avoid_on = [self.start_xy[env_ids]], [torch.ones_like(clean)]
        for k in range(nk - 1):
            sub = {key: v[env_ids] for key, v in self.robot_routes[k].items()}
            pos = rbs.robot_pose(sub, self.robot_t[k, env_ids])[0]
            if k == 0 and self.ghost:  # ghost 칸: 같이 리셋되는 짝은 시작점, 아니면 지금 자세
                pe = gh.partner(env_ids)
                both = torch.isin(pe, env_ids)
                pos = torch.where(both[:, None], self.start_xy[pe], self.robot_pose()[0][pe])
            avoid.append(pos)
            avoid_on.append(act[k] | (k == 0 and self.ghost))
        t0 = cln.start_clock(
            route, lap_s, u, torch.stack(avoid, 1), torch.stack(avoid_on, 1), scn.START_SEP_M
        )
        self.robot_t[-1, env_ids] = torch.where(clean, t0, self.robot_t[-1, env_ids])
        self.robot_priority[-1, env_ids] &= ~clean
        self.cleaner_on[env_ids] = clean

    def _cleaner_yield(self, xy, yield_m, wait_s):
        """청소 env 의 마지막 칸: 우리와 운반 로봇 중 가장 가까운 것에 clean_yield 값으로 비킴."""
        a, on = self.arena, self.cleaner_on
        states = self.robot_state()
        pos = states[-1][0]
        others = torch.zeros(len(xy), 0, 2, device=self.device)
        others_on = torch.zeros(len(xy), 0, dtype=torch.bool, device=self.device)
        if len(states) > 1:
            others = torch.stack([p for p, _, _ in states[:-1]], 1)
            others_on = torch.stack([act for _, _, act in states[:-1]], 1)
        watch = torch.where(on[:, None], cln.watch_xy(pos, xy, others, others_on), xy)
        yield_m = torch.where(on, a.robot_cleaner_yield_m, yield_m)
        wait_s = torch.where(on, a.robot_cleaner_wait_s, torch.ones_like(xy[:, 0]) * wait_s)
        return watch, yield_m, wait_s

    def our_nodes(self, ids=None) -> torch.Tensor:
        """(n, K) 우리 로봇이 잡고 있는 그래프 노드."""
        ids = slice(None) if ids is None else ids
        r = self.route[ids]
        done_arc = self.r_cum[r].gather(1, self.prog[ids][:, None])[:, 0]  # 지나온 경로
        return rbs.route_nodes_held(self.r_node_arc[r], done_arc, self.arena.robot_release_m)

    def blocked_nodes(self, k: int) -> torch.Tensor:
        """(n, K) 로봇 k 가 지나갈 수 없는 노드: 우리와 다른 로봇의 것."""
        held = self.our_nodes()
        n = self.num_envs
        rows = torch.arange(n, device=self.device)
        for j, route in enumerate(self.robot_routes):
            if j == k or (j == 0 and self.ghost):  # ghost 는 노드를 안 잡음
                continue
            act = self.robot_active[j]
            for node in rbs.robot_nodes(route, self.robot_t[j]):
                on = act & (node >= 0)
                held[rows[on], node[on]] = True
        return held

    def robot_state(self, ids=None):
        """로봇별 위치 (n, 2), yaw (n,), 활성 (n,); 비활성은 대기 위치."""
        ids = slice(None) if ids is None else ids
        out = []
        for k, route in enumerate(self.robot_routes):
            sub = {key: v[ids] for key, v in route.items()}
            pos, yaw, _ = rbs.robot_pose(sub, self.robot_t[k, ids])
            if k == 0 and self.ghost:
                pos, yaw = self.ghost_xy[ids], self.ghost_yaw[ids]
            act = self.robot_active[k, ids]
            pos = torch.where(act[:, None], pos, self.robot_park[k].expand_as(pos))
            out.append((pos, yaw, act))
        return out

    def _write_robots(self, ids) -> None:
        origins = self.scene.env_origins[ids]
        for obj, (pos, yaw, _) in zip(self.robot_objs, self.robot_state(ids), strict=True):
            pose = obj.data.default_root_pose.torch[ids].clone()
            pose[:, :2] = origins[:, :2] + pos
            z = torch.zeros_like(yaw)
            pose[:, 3:7] = torch.stack((z, z, torch.sin(yaw / 2), torch.cos(yaw / 2)), -1)
            obj.write_root_pose_to_sim_index(root_pose=pose, env_ids=ids)

    def robot_gaps(self, xy: torch.Tensor, ids=None) -> torch.Tensor:
        """(n,) 우리 중심에서 가장 가까운 활성 로봇 박스까지 거리, 없으면 inf."""
        gap = torch.full((len(xy),), float("inf"), device=self.device)
        for pos, yaw, act in self.robot_state(ids):
            gap = torch.where(act, torch.minimum(gap, rbs.robot_gap(xy, pos, yaw)), gap)
        return gap

    def robot_intent(self, xy, yaw):
        """가까운 활성 로봇 순 intent: 경로점 (n, R, P, 2) 우리 프레임, 마스크, 우선권."""
        s = self.spec
        pts, dist, act = [], [], []
        for k, (pos, _, a_) in enumerate(self.robot_state()):
            if k == 0 and self.ghost:  # 짝 로봇의 자기 전역 경로 남은 부분
                pe = gh.partner(torch.arange(len(xy), device=self.device))
                pr = self.route[pe]
                pxy, _ = self.robot_pose()
                done = gh.path_progress(
                    self.r_path[pr], self.r_cum[pr], self.r_npts[pr], self.prog[pe], pxy[pe]
                )
                p = gh.path_ahead(
                    self.r_path[pr], self.r_cum[pr], self.r_npts[pr], done, s.intent_spacing_m,
                    s.intent_points,
                )
            else:
                p = rbs.intent_points(
                    self.robot_routes[k], self.robot_t[k], s.intent_spacing_m, s.intent_points
                )
            pts.append(rbs.to_body(p, xy, yaw))
            dist.append(torch.where(a_, (pos - xy).norm(dim=-1), torch.full_like(xy[:, 0], 1e9)))
            act.append(a_)
        n, r = len(xy), s.intent_robots
        out_p = torch.zeros(n, r, s.intent_points, 2, device=self.device)
        out_m = torch.zeros(n, r, dtype=torch.bool, device=self.device)
        out_q = torch.zeros(n, r, dtype=torch.bool, device=self.device)
        if pts and not self.arena.intent_ablate:
            pts, dist, act = torch.stack(pts, 1), torch.stack(dist, 1), torch.stack(act, 1)
            order = dist.argsort(1)[:, :r]
            m = min(r, order.shape[1])
            rows = torch.arange(n, device=self.device)[:, None]
            out_p[:, :m] = pts[rows, order[:, :m]]
            out_m[:, :m] = act[rows, order[:, :m]]
            out_q[:, :m] = self.robot_priority.T[rows, order[:, :m]]
        return out_p, out_m, out_q

    def nearest_hit_kind(self, xy: torch.Tensor) -> torch.Tensor:
        """(n,) 가장 가까운 것의 HIT_KINDS 인덱스."""
        n = len(xy)
        d_static = ms.point_rect_distance(xy[:, None], self.static_rects.expand(n, -1, -1))[:, 0]
        sizes = torch.tensor(self.routes.obstacle_sizes, device=self.device)
        bxy = self.r_obstacle[self.route]
        half = 0.5 * sizes[None, :, None]
        d_box = ms.point_rect_distance(xy[:, None], torch.cat((bxy - half, bxy + half), -1))[:, 0]
        d = torch.stack((d_static, d_box, self.mover_gaps(xy), self.robot_gaps(xy)), -1)
        return d.argmin(-1)

    def _sample_movers(self, env_ids, r, chunk: int = 256) -> None:
        """env_ids 의 mover 구간을 새로 뽑는다 (벽, 선반, 박스 회피)."""
        sizes = torch.tensor(self.routes.obstacle_sizes, device=self.device)
        bounds = tuple(float(v) for v in self.routes_bounds)
        for c0 in range(0, len(env_ids), chunk):
            ids, rr = env_ids[c0 : c0 + chunk], r[c0 : c0 + chunk]
            xy = self.r_obstacle[rr]  # (n, slots, 2)
            half = 0.5 * sizes[None, :, None]
            boxes = torch.cat((xy - half, xy + half), -1)
            rects = torch.cat((self.static_rects.expand(len(ids), -1, -1), boxes), 1)
            for shape, legs in zip(ms.MOVERS, self.mover_legs, strict=True):
                new = ms.sample_legs(
                    rects,
                    bounds,
                    self.r_path[rr],
                    self.r_npts[rr],
                    self.r_start[rr],
                    self.r_goal[rr],
                    shape,
                    self.arena,
                    openings=self.mover_openings,
                )
                for k, v in new.items():
                    legs[k][ids] = v

    def _apply_splus(self, env_ids, r) -> None:
        """S+ 에피소드의 사람 구간: 틈 중심에서 경로 통로 너머로, 시계 0 에서 출발 직전, 양보 없음.
        x_cross (mover_splus_only) 는 모든 에피소드, 아니면 S+ 경로의 mover_splus_prob 비율."""
        a, dev, n_ = self.arena, self.device, len(env_ids)
        sp = self.splus
        if self._new_splus_d is not None:
            d = self._new_splus_d
            on = torch.ones(n_, dtype=torch.bool, device=dev)
            if self._new_along is not None:
                along, self.along_from[env_ids], self.along_side[env_ids] = self._new_along
                self.along_on[env_ids], on = along, ~along
        else:  # 학습 섞기: 쓸 수 있는 에피소드의 mover_splus_prob 비율 (mover_spec.splus_mix)
            u_d = torch.rand(n_, device=dev)
            u_on = torch.rand(n_, device=dev)
            ok = sp["ok"][r] & ms.kind_on(a, ms.MOVERS[0])
            on, d = ms.splus_mix(ok, sp["s_gap"][r], u_on, u_d, a.mover_splus_prob)
            usable = ok & (sp["s_gap"][r] >= ms.SPLUS_TRIGGER_M[0])
            self.splus_counts += torch.stack(
                (ok.sum(), usable.sum(), on.sum(), torch.tensor(n_, device=dev))
            )
        legs = self.mover_legs[0]  # 사람
        speed = ms.splus_speed(n_, lambda m: torch.rand(m, device=dev))
        pa, pb = sp["a"][r], sp["b"][r]
        phase = ms.splus_phase(pa, pb, speed, legs["pause"][env_ids])
        for key, v in (("a", pa), ("b", pb)):
            legs[key][env_ids] = torch.where(on[:, None], v, legs[key][env_ids])
        made = on | self.along_on[env_ids]
        legs["speed"][env_ids] = torch.where(made, speed, legs["speed"][env_ids])
        legs["phase"][env_ids] = torch.where(on, phase, legs["phase"][env_ids])
        legs["active"][env_ids] = legs["active"][env_ids] | made
        for key in ("cross", "cross_path"):
            legs[key][env_ids] = (legs[key][env_ids] & ~self.along_on[env_ids]) | on
        self.mover_yield[0, env_ids] = torch.where(made, 0.0, self.mover_yield[0, env_ids])
        self.splus_on[env_ids] = on
        self.splus_wait[env_ids] = on
        self.splus_d[env_ids] = d

    def splus_remaining(self) -> torch.Tensor:
        """(n,) 로봇의 경로상 진행점에서 S+ 틈 점까지 남은 호장 (S+ 아니면 의미 없음)."""
        rows = torch.arange(self.num_envs, device=self.device)
        left = self.splus["s_gap"][self.route] - self.r_cum[self.route, self.prog[rows]]
        return torch.where(self.r_clean[self.route], (self.mover_legs[0]["a"] - self.robot_pose()[0]).norm(dim=-1), left)

    def mover_state(self, ids=None):
        """mover 별 위치, yaw, 속도, 활성 (env 프레임)."""
        ids = slice(None) if ids is None else ids
        out = []
        for i, legs in enumerate(self.mover_legs):
            sub = {k: v[ids] for k, v in legs.items()}
            pos, yaw, vel = ms.mover_pose(sub, self.mover_t[i, ids])
            act = sub["active"]
            if i == 0 and self.along is not None:
                pos, yaw, vel, act = self._along_state(ids, pos, yaw, vel, act)
            pos = torch.where(act[:, None], pos, self.mover_park[i].expand_as(pos))
            moving = act & ~self.mover_held[i, ids]
            vel = torch.where(moving[:, None], vel, torch.zeros_like(vel))
            out.append((pos, yaw, vel, act))
        return out

    def _along_state(self, ids, pos, yaw, vel, act):
        """마주 걸어오는 사람인 env 의 자리로 바꿈. 출발점에 닿은 스텝까지는 있고 다음 스텝에 사라진다 (그 스텝의 충돌도 센다)."""
        on, r, speed = self.along_on[ids], self.route[ids], self.mover_legs[0]["speed"][ids]
        walk = self.along_from[ids] - speed * self.mover_t[0, ids]
        p, y, v = ms.along_pose(self.r_path[r], self.r_cum[r], self.r_npts[r], walk.clamp(min=0.0), self.along_side[ids], speed)
        here = walk + speed * self.step_dt > 0
        w = on[:, None]
        return torch.where(w, p, pos), torch.where(on, y, yaw), torch.where(w, v, vel), torch.where(on, here, act)

    def moving_things(self) -> list:
        """사람 위치를 아는 막기 (play.py --person_stop) 가 보는 mover 별 (위치, 속도, 활성)."""
        return [(pos, vel, act) for pos, _, vel, act in self.mover_state()]

    def person_on_path(self, side_m: float, reach_m: float) -> torch.Tensor:
        """(n,) 사람 (참 위치) 이 우리 경로 위, 로봇 앞 reach_m 안에 있는지 (person_rule.ahead_on_path)."""
        pos, _, _, act = self.mover_state()[0]
        r = self.route
        _, on = pr.ahead_on_path(
            self.r_path[r], self.r_cum[r], self.r_npts[r], self.prog, self.robot_pose()[0], pos, side_m, reach_m
        )
        return on & act

    def set_person_band(self, source: str, spec) -> None:
        """평가 전용 띠 규칙을 켬 (play.py --person_band). source true: 사람의 참 위치 · 속도, vision: 정책의 비전 칸과
        속도 칸이 받는 것과 같은 탐지 (늦음 · 놓침 · 오차 · 오분류). watch: 참 위치로 판단만 하고 로봇은 정책대로 간다. 이때
        기록의 known 은 정책의 비전 칸이나 속도 칸에 지금 사람이 있는지다."""
        if source in ("vision", "watch") and self.vision is None:
            raise ValueError(f"--person_band {source} needs vision_obs=1")
        self.band_watch = source == "watch"
        self.person_band = pb.BandRule(self.num_envs, self.step_dt, self.device, self.static_rects, spec)
        if source == "vision":
            self.person_fit = pb.PersonFit(self.num_envs, self.step_dt, self.vision.slots, self.device, spec.person_r)
            self.person_fit.start(*self.robot_pose())
        self.last_ep_band = torch.zeros(self.num_envs, len(pb.STATE) + 2, device=self.device)

    def person_band_step(self, target):
        if self.person_fit is None:
            pos, _, vel, known = self.mover_state()[0]
        else:
            pos, vel, known = self.person_fit.now(self.episode_length_buf)
        r = self.route
        cap = self.v_cap if self.cap_active else torch.full_like(self.v_cap, ts.ACTION_LIMITS.v_max)
        out, hold = self.person_band.step(
            target, self.r_path[r], self.r_cum[r], self.r_npts[r], self.prog, *self.robot_pose(), cap, pos, vel, known
        )
        if not self.band_watch:
            return out, hold
        seen = self.vision_out[:, 0] * self.vision_out[:, 1] > 0  # 비전 칸의 목표가 사람
        if self.person_vel is not None:
            seen = seen | (self.person_vel_out[:, 2] > 0)
        self.person_band.set_known(seen)
        return target, hold

    def _write_movers(self, ids) -> None:
        origins = self.scene.env_origins[ids]
        for obj, (pos, yaw, _, _) in zip(self.mover_objs, self.mover_state(ids), strict=True):
            pose = obj.data.default_root_pose.torch[ids].clone()
            pose[:, :2] = origins[:, :2] + pos
            z = torch.zeros_like(yaw)
            pose[:, 3:7] = torch.stack((z, z, torch.sin(yaw / 2), torch.cos(yaw / 2)), -1)
            # 정지 상태로 스텝마다 순간이동: 라이다가 mover_state() 를 그대로 봄
            v6 = torch.zeros(len(pos), 6, device=self.device)
            obj.write_root_pose_to_sim_index(root_pose=pose, env_ids=ids)
            obj.write_root_velocity_to_sim_index(root_velocity=v6, env_ids=ids)

    def mover_gaps(self, xy: torch.Tensor, ids=None) -> torch.Tensor:
        """(n,) 로봇 중심에서 활성 mover 표면까지 거리, 사람 안이면 음수, 없으면 inf."""
        gap = torch.full((len(xy),), float("inf"), device=self.device)
        for shape, (pos, yaw, _, act) in zip(ms.MOVERS, self.mover_state(ids), strict=True):
            g = ms.surface_gap(shape, xy, pos, yaw)
            gap = torch.where(act, torch.minimum(gap, g), gap)
        return gap

    def action_target(self, actions: torch.Tensor) -> torch.Tensor:
        if self.arena.person_residual and self._routes_ready:  # 행동은 보정이고, 목표는 원래 주행 (표와 보정은 person_table.step 에서)
            self.person_table.action = actions
            return person_pilot.track_target(self)
        if not (self._routes_ready and self.cap_active):
            return super().action_target(actions)  # ppo_k 변환 그대로
        return ts.action_to_target(actions, v_cap=self.v_cap)

    def reward_v_cap(self) -> torch.Tensor | None:
        return self.v_cap if self._routes_ready and self.cap_active else None

    def wait_scale(self):
        """이동 시간 대기는 에피소드 상한을 따름: 고정 상한이면 1, 아니면 (n,)."""
        return ts.NAV_SPEED_MPS / self.v_cap if self.cap_active else 1.0

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        if self._routes_ready:
            self.prev_target = self.target.clone()
            self._vision_due = True  # 이 스텝 뒤의 관측에서 비전 모델을 한 번 돌림
        super()._pre_physics_step(actions)
        if self._routes_ready:
            s = self.spec
            self.target_flipped, self.target_sign = ts.flip_step(
                self.target[:, 1], self.target_sign, s.flip_deadband
            )
            flipped, self.cmd_sign = ts.flip_step(self.cmd[:, 1], self.cmd_sign, s.flip_deadband)
            self.cmd_flips += flipped.float()
            xy, _ = self.robot_pose()
            if self.person_meter is not None:
                pos, _, vel, on = self.mover_state()[0]
                now = self.episode_length_buf * self.step_dt
                self.person_meter.step(now, xy, pos, vel, on, self.cmd[:, 0], self.v_cap)
            for i, (shape, legs) in enumerate(zip(ms.MOVERS, self.mover_legs, strict=True)):
                t, self.mover_wait[i], _ = ms.yield_step(
                    legs,
                    self.mover_t[i],
                    self.step_dt,
                    shape,
                    xy,
                    self.mover_yield[i],
                    self.mover_wait[i],
                    self.arena.mover_wait_s * self.wait_scale(),
                )
                if i == 0 and self.splus is not None:  # S+ 사람은 로봇이 d 안에 올 때까지 틈에서 기다림
                    t, self.splus_wait = ms.splus_clock(
                        t, self.splus_wait, self.splus_remaining(), self.splus_d
                    )
                self.mover_held[i] = t == self.mover_t[i]
                self.mover_t[i] = t
            all_ids = torch.arange(self.num_envs, device=self.device)
            self._write_movers(all_ids)
            a = self.arena
            if self.ghost:  # 짝 학습 로봇의 이 스텝 시작 자세
                xy_all, yaw_all = self.robot_pose()
                pe = gh.partner(all_ids)
                self.ghost_xy = self.ghost_pose(xy_all[pe], yaw_all[pe])
                self.ghost_yaw = yaw_all[pe].clone()
            for k, route in enumerate(self.robot_routes):
                if k == 0 and self.ghost:
                    continue
                # 앞선 로봇이 먼저 움직인 뒤: 한 스텝에 두 로봇이 한 노드를 못 잡음
                blocked = self.blocked_nodes(k) if a.robot_reserve else None
                yield_m = torch.where(self.robot_priority[k], 0.0, a.robot_yield_m)
                watch, wait_s = xy, a.robot_wait_s * self.wait_scale()
                if self.cleaner is not None and k == len(self.robot_routes) - 1:
                    watch, yield_m, wait_s = self._cleaner_yield(xy, yield_m, wait_s)
                self.robot_t[k], self.robot_wait[k], self.robot_back[k] = rbs.robot_step(
                    route,
                    self.robot_t[k],
                    self.robot_wait[k],
                    self.robot_back[k],
                    self.step_dt,
                    watch,
                    yield_m,
                    wait_s,
                    a.robot_backoff_s * self.wait_scale(),
                    retreat=bool(a.robot_retreat),
                    lock_m=a.robot_lock_m,
                    blocked=blocked,
                    node_m=a.robot_reserve_m,
                )
            if self.robot_objs:
                self._write_robots(all_ids)

    def obstacle_xy(self) -> torch.Tensor:
        """(N, slots, 2) 장애물 박스 중심 (env 프레임)."""
        org = self.scene.env_origins[:, :2]
        return torch.stack([o.data.root_pos_w.torch[:, :2] - org for o in self.obstacles], 1)

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        xy, yaw = self.robot_pose()
        self.end_pose = torch.cat((xy, yaw[:, None]), -1)  # 스텝 끝 자세: 끝난 env 는 바로 뒤에 새 자리로 옮겨짐
        self._follow(torch.arange(self.num_envs, device=self.device), xy, yaw)
        self.mover_gap = torch.minimum(self.mover_gap, self.mover_gaps(xy))
        self.robot_gap_min = torch.minimum(self.robot_gap_min, self.robot_gaps(xy))
        self.hit_kind = self.nearest_hit_kind(xy)
        self.success, self.collided, self.oob = ts.episode_outcome(
            self.d_goal, self.max_contact_force(), xy, self.start_xy, self.spec
        )
        clear = self.footprint_clearance(xy, yaw)
        self._track_robots(xy)
        graze = arena.graze_flags(clear, self.arena.graze_m)
        self.graze_only = graze & ~self.collided  # 접촉 센서가 못 본 것
        self.collided = self.collided | graze
        self.success = self.success & ~graze
        self.oob = self.oob & ~graze
        self._stuck_update(xy)  # 빠져나옴 판정 (escape_env)
        term, time_out = ts.split_dones(
            self.success | self.collided | self.oob,
            self.episode_length_buf,
            self.ep_limit if self.cap_active else self.max_episode_length,
        )
        if self.ghost:  # 짝은 같이 끝남: ghost 와 부딪힌 충돌은 짝도 충돌
            mutual = self.collided & (self.robot_clear[:, 0] <= gh.HIT_M)
            term, time_out, self.ghost_hit_by = gh.pair_dones(term, time_out, mutual)
            self.collided = self.collided | self.ghost_hit_by
            self.success = self.success & ~self.ghost_hit_by
            self.oob = self.oob & ~self.ghost_hit_by
        return term, time_out

    def _track_robots(self, xy) -> None:
        """이번 스텝 전후 위치, 로봇 속력, 만남 지표를 갱신한다 (footprint_clearance 뒤).
        관측에는 안 들어가고 보상에는 social_reward 항이 켜졌을 때만 들어감."""
        self.our_step_prev = self.our_last_xy
        self.our_last_xy = xy.clone()
        # 우리 속력도 로봇처럼 이번 스텝 위치 변화로 (평면 속력)
        self.our_speed = (self.our_last_xy - self.our_step_prev).norm(dim=-1) / self.step_dt
        if not self.robot_objs:
            return
        pos = torch.stack([p for p, _, _ in self.robot_state()], 1)
        self.robot_speed = (pos - self.robot_last_xy).norm(dim=-1) / self.step_dt
        self.robot_step_prev = self.robot_last_xy
        self.robot_last_xy = pos
        enc.update(self.enc, self.robot_clear, self.our_speed, self.robot_speed, self.step_dt)

    def footprint_clearance(self, xy, yaw) -> torch.Tensor:
        """(n,) 우리 발자국에서 가장 가까운 장애물까지 거리, 벽/선반/박스 몫은 self.wall_clear 에 저장."""
        n = len(xy)
        xy, h = arena.footprint_box(xy, yaw, self.arena.footprint_x, self.arena.footprint_y)
        sizes = torch.tensor(self.routes.obstacle_sizes, device=self.device)
        bxy = self.r_obstacle[self.route]
        half = 0.5 * sizes[None, :, None]
        boxes = torch.cat((bxy - half, bxy + half), -1)
        rects = torch.cat((self.static_rects.expand(n, -1, -1), boxes), 1)
        self.block_rects = rects  # R3 접근 벌점의 가림 판정이 다시 씀
        self.wall_clear = arena.footprint_clearance(xy, yaw, h, rects)
        clear = self.wall_clear
        inf = torch.full_like(clear, float("inf"))
        dyn = inf  # mover 와 로봇 몫 (social_reward)
        for shape, (pos, myaw, _, act) in zip(ms.MOVERS, self.mover_state(), strict=True):
            if shape.kind == "cylinder":
                c = arena.cylinder_clearance(xy, yaw, h, pos, shape.size[0])
            else:
                hm = (0.5 * shape.size[0], 0.5 * shape.size[1])
                c = arena.box_clearance(xy, yaw, h, pos, myaw, hm)
            if shape is ms.MOVERS[0]:  # 사람 (사람 근접 항)
                self.person_clear = torch.where(act, c, inf)
            dyn = torch.minimum(dyn, torch.where(act, c, inf))
        hr = (0.5 * rbs.ROBOT.size[0], 0.5 * rbs.ROBOT.size[1])
        for k, (pos, ryaw, act) in enumerate(self.robot_state()):
            c = arena.box_clearance(xy, yaw, h, pos, ryaw, hr)
            self.robot_clear[:, k] = torch.where(act, c, inf)
            dyn = torch.minimum(dyn, self.robot_clear[:, k])
        self.dyn_clear = dyn
        clear = torch.minimum(clear, dyn)
        return clear

    def _get_rewards(self) -> torch.Tensor:
        d_prev = self.d_prev.clone() if self._routes_ready and self.stuck is not None else None
        rew = super()._get_rewards()
        if not self._routes_ready:
            return rew
        a = self.arena
        pen = arena.near_wall_penalty(self.wall_clear, a.near_wall_m, a.w_near_wall)
        terms = {"near_wall": pen}
        s = self.spec
        if s.w_action_rate or s.w_w_flip:
            terms.update(
                ts.action_rate_terms(self.target, self.prev_target, self.target_flipped, s)
            )
        # 움직이는 것 근처 항: 켠 것만 더하고 기록 (끄면 이전과 같은 보상과 로그)
        if a.near_dyn_m > 0 and a.w_near_dyn:
            terms["near_dyn"] = sr.near_dyn_penalty(self.dyn_clear, a.near_dyn_m, a.w_near_dyn)
        if a.yield_m > 0 and a.w_yield:
            terms["yield"] = sr.yield_reward(
                self.robot_clear, self.robot_priority.T, self.robot_step_prev, self.robot_last_xy,
                self.our_step_prev, self.our_last_xy, a.yield_m, a.w_yield,
            )
        if a.block_m > 0 and a.w_block:
            terms["block"] = sr.block_penalty(
                self.robot_clear, self.our_speed, self.robot_speed, a.block_m,
                a.block_v_mps, a.w_block,
            )
        if a.w_person_collision or (a.person_near_m > 0 and a.w_person_near):
            xy, _ = self.robot_pose()
            gaps = torch.stack(
                [torch.where(act, ms.surface_gap(shape, xy, pos, myaw), torch.full_like(xy[:, 0], float("inf")))
                 for shape, (pos, myaw, _, act) in zip(ms.MOVERS, self.mover_state(), strict=True)],
                -1,
            )
            hit = sr.person_hit(self.collided, self.hit_kind == HIT_KINDS.index("mover"), gaps)
            terms.update(sr.person_terms(hit, self.person_clear, s.w_collision, a))
        if a.approach_m > 0 and a.w_approach:
            pos, _, vel, act = self.mover_state()[0]
            v = (self.our_last_xy - self.our_step_prev) / self.step_dt
            pen = sr.approach_penalty(self.our_last_xy, v, pos, vel, act, self.v_cap, a)
            seen = ~sr.sight_blocked(self.our_last_xy, pos, self.block_rects)
            terms["approach"] = pen * seen
        if a.wait_free_m > 0:
            on = self.person_on_path(a.wait_free_side_m, a.wait_free_m)
            terms["wait_free"] = sr.wait_free(on, self.our_speed, s.w_time)
        terms.update(self._stuck_terms(d_prev))  # 빠져나오기 보상 후보: 끄면 빈 dict
        for k, v in terms.items():
            self.ep_reward_terms.setdefault(k, torch.zeros_like(v))
            self.ep_reward_terms[k] += v
        return rew + sum(terms.values())

    def lidar_history(self, ranges: torch.Tensor) -> torch.Tensor | None:
        """이전 섹터 벡터 (n, frames - 1, sectors), 최신 먼저, stride 스텝 간격.
        새 에피소드는 모든 칸을 현재 프레임으로 채움. 스텝마다 한 번 부름."""
        s = self.spec
        if s.lidar_frames <= 1:
            return None
        cur = ts.lidar_sectors(ranges, s) / s.lidar_obs_max
        buf = torch.cat((cur[:, None], self.lid_buf[:, :-1]), 1)
        fresh = self.lid_fresh[:, None, None]
        self.lid_buf = torch.where(fresh, cur[:, None].expand_as(buf), buf)
        self.lid_fresh[:] = False
        return self.lid_buf[:, s.lidar_stride_steps :: s.lidar_stride_steps]

    def vision_objects(self):
        """비전 후보 물체 (n, K): 중심, yaw, 반 크기, 반지름, 활성, 참 종류 (task_spec.VISION_KINDS 번호).
        사람과 카트 mover, 스크립트 로봇, 경로의 정적 상자 (종류는 카트) 순서."""
        n, dev = self.num_envs, self.device
        cen, oy, half, rad, act, kind = [], [], [], [], [], []
        zero2 = torch.zeros(n, 2, device=dev)
        for shape, (pos, myaw, _, a_) in zip(ms.MOVERS, self.mover_state(), strict=True):
            cen.append(pos)
            oy.append(myaw)
            if shape.kind == "cylinder":
                half.append(zero2)
                rad.append(torch.full((n,), shape.size[0], device=dev))
            else:
                half.append(torch.tensor((0.5 * shape.size[0], 0.5 * shape.size[1]), device=dev).expand(n, 2))
                rad.append(torch.zeros(n, device=dev))
            act.append(a_)
            kind.append(vsim.PERSON if shape is ms.MOVERS[0] else vsim.CART)
        hr = torch.tensor((0.5 * rbs.ROBOT.size[0], 0.5 * rbs.ROBOT.size[1]), device=dev)
        for pos, ryaw, a_ in self.robot_state():
            cen.append(pos)
            oy.append(ryaw)
            half.append(hr.expand(n, 2))
            rad.append(torch.zeros(n, device=dev))
            act.append(a_)
            kind.append(vsim.ROBOT)
        sizes = self.routes.obstacle_sizes
        bxy, bon = self.r_obstacle[self.route], self.r_obstacle_on[self.route]
        for k_, side in enumerate(sizes):
            cen.append(bxy[:, k_])
            oy.append(torch.zeros(n, device=dev))
            half.append(torch.full((n, 2), 0.5 * side, device=dev))
            rad.append(torch.zeros(n, device=dev))
            act.append(bon[:, k_])
            kind.append(vsim.CART)
        kinds = torch.tensor(kind, device=dev).expand(n, -1)
        return (torch.stack(cen, 1), torch.stack(oy, 1), torch.stack(half, 1), torch.stack(rad, 1),
                torch.stack(act, 1), kinds)

    def vision_block(self, xy, yaw) -> torch.Tensor:
        """비전 블록 V (n, 8). 제어 스텝마다 한 번 잡음 모델을 돌리고, 같은 스텝에 다시 부르면 그 값을 씀."""
        if self._vision_due:
            cen, oy, half, rad, act, kind = self.vision_objects()
            dist, bearing, vis = vsim.candidate_truth(
                xy, yaw, cen, oy, half, rad, act, self.lidar_ranges(), self.vision.fov_half
            )
            has, k_, d, b, age = self.vision.step(self.episode_length_buf, dist, bearing, vis, kind)
            if self.person_fit is not None:
                vm = self.vision
                det = vm.last_det & (vm.kind == vsim.PERSON)
                self.person_fit.step(self.episode_length_buf, xy, yaw, det, vm.stamp_step, vm.dist, vm.bearing)
            self.vision_out = ts.vision_block(has, k_, d, b, age)
            if self.person_vel is not None:
                out = self.person_vel_step(xy, yaw)
                self.person_vel_out = torch.zeros_like(out) if self.arena.person_vel_ablate else out
            if self.person_mem is not None:
                vm = self.vision
                self.person_mem_out = self.person_mem.step(
                    self.episode_length_buf, xy, yaw, vm.last_det, vm.kind == vsim.PERSON, vm.stamp_step, vm.dist, vm.bearing
                )
            self._vision_due = False
        return self.vision_out

    def person_vel_step(self, xy, yaw) -> torch.Tensor:
        """사람 속도 블록 (n, 3): 이번 스텝에 받은 비전 탐지 가운데 종류가 사람인 것 (오분류 포함) 으로
        실물 추적 노드의 규칙 (person_velocity) 을 돌림. vision.step() 바로 뒤에 부름.
        실물의 "지금" (ce0122630) = 마지막 프레임 촬영 시각 + 받기까지 늦음 + 받은 뒤 지난 시간 = 지금 스텝
        (시뮬은 시계가 맞음). 그래서 나이에 비전 지연이 들어간다."""
        pv_, vm = self.person_vel, self.vision
        step = self.episode_length_buf
        pv_.record_pose(step, xy, yaw)
        pv_.received(vm.last_got, step)
        pv_.add(vm.last_det & (vm.kind == vsim.PERSON), vm.stamp_step, vm.dist, vm.bearing)
        f, l_, ok = pv_.heading_velocity(step, step, yaw)
        return ts.person_vel_block(f.float(), l_.float(), ok)

    def scene_hashes(self) -> list[str]:
        """env 마다 지금 에피소드 초기 장면 (경로, 출발 · 목표, 상한, mover · 로봇 · S+ 설정) 의 sha256.
        play.py 가 첫 스텝 전에 불러 같은 평가 seed 의 실행끼리 첫 에피소드가 같은지 본다 (계획 7-1)."""
        n = self.num_envs
        parts = [self.route, self.start_xy, self.start_yaw, self.goal_xy, self.v_cap, self.ep_limit,
                 self.splus_on, self.splus_d, self.cleaner_on, self.scen_pick, self.ghost_kind,
                 self.robot_t.T, self.robot_active.T, self.robot_priority.T, self.mover_yield.T,
                 self.mover_t.T, self.lidar_scale, self.handover_start, self.corner_start,
                 self.cmd]  # cmd: 인계 출발의 초기 (0, w0) (_spin_up)
        if self.along is not None:
            parts += [self.along_on, self.along_from, self.along_side]
        for legs in self.mover_legs:
            parts += [legs[k_] for k_ in sorted(legs)]
        for route in self.robot_routes:
            parts += [route[k_] for k_ in sorted(route)]
        rows = torch.cat([p.reshape(n, -1).double() for p in parts], 1).cpu().numpy()
        return [hashlib.sha256(row.tobytes()).hexdigest() for row in rows]

    def privileged_states(self, xy, yaw) -> torch.Tensor:
        """크리틱 전용 항목: 움직이는 물체와 로봇의 실제 위치, 속도."""
        pos, vel, on = [], [], []
        for p, _, v, a_ in self.mover_state():
            pos.append(p)
            vel.append(v)
            on.append(a_)
        for k, (p, _, a_) in enumerate(self.robot_state()):
            pos.append(p)
            vel.append((p - self.robot_prev_xy[:, k]) / self.step_dt)
            on.append(a_)
            self.robot_prev_xy[:, k] = p
        return ts.privileged_block(
            torch.stack(pos, 1), torch.stack(vel, 1), torch.stack(on, 1), xy, yaw
        )

    def _get_observations(self) -> dict:
        if not self._routes_ready:
            out = super()._get_observations()  # 경로가 생기기 전엔 intent 없음
            if self.cfg.state_space:
                out["critic"] = torch.zeros(self.num_envs, self.cfg.state_space, device=self.device)
            return out
        intent = mask = prio = None
        xy, yaw = self.robot_pose()
        if self.spec.intent_robots:
            intent, mask, prio = self.robot_intent(xy, yaw)
        if self.person_table is not None and self.person_table.due:
            self.person_table.look()
        ranges = self.obs_lidar_ranges()
        obs = ts.build_observation(
            ranges,
            self.la_dist,
            self.la_ang,
            self.body_velocity(),
            self.spec,
            intent=intent,
            intent_mask=mask,
            intent_priority=prio,
            prev_target=self.target,
            lidar_history=self.lidar_history(ranges),
            speed_cap=self.v_cap,
            vision=self.vision_block(xy, yaw) if self.vision is not None else None,
            # vision_block (위 인자, 왼쪽부터 평가) 이 이번 스텝의 사람 속도와 마지막으로 본 사람도 채움
            person_vel=self.person_vel_out if self.person_vel is not None else None,
            person_mem=self.person_mem_out if self.person_mem is not None else None,
            fusion=self.person_table.features() if self.spec.fusion_obs else None,
        )
        out = {"policy": obs}
        if self.cfg.state_space:
            out["critic"] = self.privileged_states(xy, yaw)
        return out
