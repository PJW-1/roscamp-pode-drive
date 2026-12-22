"""StoreArenaEnv 의 막힘 시작과 빠져나오기 몫 (mixin, Isaac 없이 import 됨). ESCAPE.md 참고.

store_arena_env 는 정해진 자리에서 _stuck_* 를 부른다. stuck_start_prob 0 이면 self.stuck 이 None 이고
모든 메서드가 아무것도 안 바꾼다 (난수도 안 뽑음).
"""

from __future__ import annotations

import numpy as np
import torch

import arena_spec as arena
import escape_reward as er
import stuck_spec as ss


class StuckStartMixin:
    ACTION_V_MAX = arena.ts.ACTION_LIMITS.v_max  # 진행 항의 최고속도 (reward_v_cap 이 None 일 때)

    def _stuck_init(self, site, static: np.ndarray) -> None:
        a, dev, n = self.arena, self.device, self.num_envs
        self.stuck = None
        if a.stuck_start_prob <= 0:
            return
        if self.scen_names or a.ghost_pairs:
            raise ValueError("stuck_start_prob does not mix with robot_scenario or ghost_pairs")
        if a.mover_splus_prob > 0 or a.mover_splus_only:
            # S+ 가 갇힌 에피소드의 꺼 둔 사람을 다시 켜고, S+ 로 고른 경로를 갇힌 자세의 경로가 덮는다
            raise ValueError("stuck_start_prob does not mix with mover_splus_prob or mover_splus_only")
        if a.stuck_set not in ("train", "heldout"):
            raise ValueError(f"stuck_set must be train or heldout, got {a.stuck_set!r}")
        kmap = ss.keepout_map(site)
        table = ss.build_table(a, site, static, self.routes, kmap)
        rows = table.select(ss.parse_kinds(a.stuck_kinds), held=a.stuck_set == "heldout")
        if a.stuck_rows:
            want = [int(x) for x in a.stuck_rows.split(",")]
            if not a.stuck_eval or not set(want) <= set(rows.tolist()):
                raise ValueError(f"stuck_rows needs stuck_eval=1 and rows of this set and kinds, got {a.stuck_rows}")
            rows = np.array(want)
        if len(rows) == 0:
            raise ValueError("no stuck start poses for these settings")
        self.stuck_digest = ss.table_digest(table)
        print(f"[ARENA] stuck starts {table.counts()}, using {len(rows)} {a.stuck_set} rows, "
              f"table {self.stuck_digest}")
        t = torch.as_tensor
        self.stuck = {
            "route": t(table.route[rows], device=dev),
            "xy": t(table.xy[rows], dtype=torch.float32, device=dev),
            "yaw": t(table.yaw[rows], dtype=torch.float32, device=dev),
            "prog": t(table.prog[rows], device=dev),
            "kind": t(table.kind[rows], device=dev),
            "clear": t(table.clear[rows], dtype=torch.float32, device=dev),
            "row": t(rows, device=dev),  # 표 전체의 행 번호 (평가 짝짓기용)
        }
        self.ko_closed = t(kmap.closed, device=dev)
        self.ko_depth = t(kmap.depth, dtype=torch.float32, device=dev)
        f32 = dict(device=dev, dtype=torch.float32)
        self.stuck_kind = torch.full((n,), -1, dtype=torch.long, device=dev)
        self.stuck_row = torch.full((n,), -1, dtype=torch.long, device=dev)
        self.stuck_resets = torch.zeros(n, dtype=torch.long, device=dev)
        self.escaped = torch.zeros(n, dtype=torch.bool, device=dev)
        self.esc_prev = torch.zeros(n, dtype=torch.bool, device=dev)
        self.esc_t = torch.full((n,), float("inf"), **f32)
        self.esc_phi = torch.zeros(n, **f32)
        self.esc_phi_now = torch.zeros(n, **f32)
        self.last_ep_stuck_kind = torch.full((n,), -1, dtype=torch.long, device=dev)
        self.last_ep_stuck_row = torch.full((n,), -1, dtype=torch.long, device=dev)
        self.last_ep_esc_s = torch.full((n,), float("inf"), **f32)

    def keepout_at(self, xy: torch.Tensor):
        """(금지 칸인지, 깊이 [m]) (n,): stuck_spec.KeepoutMap.lookup 과 같은 칸."""
        ny, nx = self.ko_closed.shape
        i = torch.floor(xy[:, 0] / ss.MASK_M + 1e-6).long()
        j = torch.floor(xy[:, 1] / ss.MASK_M + 1e-6).long()
        ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
        i, j = i.clamp(0, nx - 1), j.clamp(0, ny - 1)
        return self.ko_closed[j, i] & ok, torch.where(ok, self.ko_depth[j, i], 0.0)

    def _stuck_draw(self, n: int, yaw: torch.Tensor) -> torch.Tensor:
        """sample_start 안: 막힘 에피소드를 뽑아 경로와 yaw 를 덮고 코너 · 인계 시작을 끔."""
        dev, st, m = self.device, self.stuck, len(self.stuck["route"])
        pick = torch.rand(n, device=dev) < self.arena.stuck_start_prob
        if self.arena.stuck_eval:
            ids = self._reset_ids
            row = (ids + self.stuck_resets[ids] * self.num_envs) % m
            self.stuck_resets[ids] += 1
        else:
            row = torch.randint(0, m, (n,), device=dev)
        self._new_stuck_pick, self._new_stuck_row = pick, row
        self._new_route = torch.where(pick, st["route"][row], self._new_route)
        self._new_corner = self._new_corner & ~pick
        self._new_handover = self._new_handover & ~pick
        self._new_w0 = torch.where(pick, 0.0, self._new_w0)
        return torch.where(pick, st["yaw"][row], yaw)

    def _stuck_start_xy(self, xy: torch.Tensor) -> torch.Tensor:
        if self.stuck is None or not self._routes_ready:
            return xy
        return torch.where(self._new_stuck_pick[:, None], self.stuck["xy"][self._new_stuck_row], xy)

    def _stuck_reset(self, env_ids) -> None:
        """_reset_idx 안 (진행 인덱스 0 다음, _follow 전): 진행점, 종류, 빠져나옴 상태."""
        if self.stuck is None:
            return
        st, pick, row = self.stuck, self._new_stuck_pick, self._new_stuck_row
        self.prog[env_ids] = torch.where(pick, st["prog"][row], self.prog[env_ids])
        self.stuck_kind[env_ids] = torch.where(pick, st["kind"][row], -1)
        self.stuck_row[env_ids] = torch.where(pick, st["row"][row], -1)
        self.escaped[env_ids] = False
        self.esc_prev[env_ids] = False
        self.esc_t[env_ids] = float("inf")
        _, depth = self.keepout_at(st["xy"][row])  # E1 시작 퍼텐셜: 표의 시작 여유와 깊이
        a = self.arena
        phi0 = er.potential(st["clear"][row], depth, a.escape_clear_m, a.escape_depth_m)
        self.esc_phi[env_ids] = torch.where(pick, phi0, 1.0)

    def _stuck_quiet_movers(self, env_ids) -> None:
        if self.stuck is None or self.arena.stuck_dynamic:
            return
        on = self.stuck_kind[env_ids] >= 0
        for legs in self.mover_legs:
            legs["active"][env_ids] &= ~on

    def _stuck_quiet_robots(self, env_ids) -> None:
        if self.stuck is None or self.arena.stuck_dynamic or not len(self.robot_objs):
            return
        on = self.stuck_kind[env_ids] >= 0
        self.robot_active[:, env_ids] &= ~on
        self.cleaner_on[env_ids] &= ~on

    def _stuck_update(self, xy: torch.Tensor) -> None:
        """_get_dones 안 (발자국 여유와 충돌 판정 뒤): 빠져나옴 상태와 퍼텐셜."""
        if self.stuck is None:
            return
        a = self.arena
        inside, depth = self.keepout_at(xy)
        now = er.escaped_now(self.wall_clear, inside, self.collided, a.escape_clear_m)
        now &= self.stuck_kind >= 0
        self.esc_prev = self.escaped.clone()
        first = now & ~self.escaped
        t = self.episode_length_buf.float() * self.step_dt
        self.esc_t = torch.where(first, t, self.esc_t)
        self.escaped |= now
        phi = er.potential(self.wall_clear, depth, a.escape_clear_m, a.escape_depth_m)
        self.esc_phi_now = torch.where(self.escaped, 1.0, phi)

    def _stuck_terms(self, d_prev) -> dict:
        """_get_rewards 안: 켠 보상 후보 항 (모두 끄면 빈 dict)."""
        if self.stuck is None:
            return {}
        a = self.arena
        prev = self.esc_phi
        active = (self.stuck_kind >= 0) & ~self.esc_prev
        top = self.reward_v_cap()
        top = self.ACTION_V_MAX if top is None else top
        prog = er.progress_term(d_prev, self.d_now, self.spec.w_progress, top, self.spec.control_dt)
        terms = er.escape_terms(a, active, self.escaped, prev, self.esc_phi_now, prog)
        self.esc_phi = self.esc_phi_now.clone()
        return terms

    def _stuck_snapshot(self, env_ids) -> None:
        """_reset_idx 머리: 끝난 에피소드 값."""
        if self.stuck is None:
            return
        self.last_ep_stuck_kind[env_ids] = self.stuck_kind[env_ids]
        self.last_ep_stuck_row[env_ids] = self.stuck_row[env_ids]
        self.last_ep_esc_s[env_ids] = self.esc_t[env_ids]

    def stuck_records(self, counted) -> dict:
        """play.py: 센 에피소드의 막힘 종류 (-1 보통 시작), 빠져나온 시각, 표 행."""
        if self.stuck is None:
            k = int(counted.sum())
            return {"kind": [-1] * k, "esc_s": [float("inf")] * k, "row": [-1] * k}
        return {
            "kind": self.last_ep_stuck_kind[counted].tolist(),
            "esc_s": self.last_ep_esc_s[counted].tolist(),
            "row": self.last_ep_stuck_row[counted].tolist(),
        }
