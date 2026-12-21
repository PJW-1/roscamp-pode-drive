"""막힘 빠져나오기 판정, 보상 후보 E1 · E2, 평가 요약 (시뮬레이터 없이). ESCAPE.md 참고.

E0 은 기존 보상 그대로 (막힘 시작만 켬). 후보 가중치가 모두 0 이면 escape_terms 는 빈 dict 라 보상과
로그가 이전과 같다.
"""

from __future__ import annotations

import numpy as np
import torch


def escaped_now(clear: torch.Tensor, in_keepout: torch.Tensor, collided: torch.Tensor,
                clear_m: float) -> torch.Tensor:
    """(n,) 이 스텝에 빠져나옴: 벽 · 선반 · 상자 여유 >= clear_m, 중심이 금지 칸 밖, 충돌 아님."""
    return (clear >= clear_m) & ~in_keepout & ~collided


def potential(clear: torch.Tensor, depth: torch.Tensor, clear_m: float, depth_m: float):
    """E1 의 퍼텐셜 (n,) in [0, 1]: 여유 몫과 금지 구역 깊이 몫 중 작은 것. 빠져나오면 1."""
    c = (clear / clear_m).clamp(0.0, 1.0)
    k = 1.0 - (depth / depth_m).clamp(0.0, 1.0)
    return torch.minimum(c, k)


def escape_terms(spec, active, just_escaped, phi_prev, phi_now, progress) -> dict:
    """켠 후보의 스텝 보상 항.
    active: 막힘 에피소드이고 이 스텝 전에는 아직 못 빠져나옴 (n,) bool
    just_escaped: 이 스텝에 처음 빠져나옴, progress: 기존 진행 항 값 (n,)
    E1 w_escape_shaping: w (phi_now - phi_prev), active 동안만 (합은 w (1 - phi0) 로 막힘)
    E2 w_escape_bonus: 처음 빠져나올 때 한 번, escape_free_back 1: active 동안 음의 진행 항을 되돌림
    """
    terms = {}
    a = active.float()
    if spec.w_escape_shaping:
        terms["escape_shaping"] = spec.w_escape_shaping * (phi_now - phi_prev) * a
    if spec.w_escape_bonus:
        terms["escape_bonus"] = spec.w_escape_bonus * (just_escaped & active).float()
    if spec.escape_free_back:
        terms["escape_free_back"] = (-progress).clamp(min=0.0) * a
    return terms


def progress_term(d_prev, d_now, w_progress: float, top, dt: float) -> torch.Tensor:
    """task_spec.compute_reward 의 진행 항과 같은 식."""
    return w_progress * (d_prev - d_now) / (top * dt)


def summary(kind: np.ndarray, esc_s: np.ndarray, codes: np.ndarray, keys, kinds, escape_s: float,
            row: np.ndarray | None = None) -> dict:
    """막힘 종류별 결과. kind -1 은 보통 시작. esc_s 는 빠져나온 시각 (못 나오면 inf).
    escape_rate: escape_s 안에 빠져나온 비율 (충돌 뒤에는 나올 수 없음)."""
    out = {}
    names = ["all_stuck", *kinds]
    for i, name in enumerate(names):
        sel = kind >= 0 if i == 0 else kind == i - 1
        m = int(sel.sum())
        if m == 0:
            continue
        e = esc_s[sel]
        ok = e <= escape_s
        row_out = {"episodes": m, "escape_rate": round(float(ok.mean()), 4)}
        for j, k in enumerate(keys):
            row_out[k] = round(float((codes[sel] == j).mean()), 4)
        coll = codes[sel] == list(keys).index("collision")
        row_out["collision_before_escape"] = round(float((coll & ~np.isfinite(e)).mean()), 4)
        row_out["escape_s_mean"] = round(float(e[ok].mean()), 2) if ok.any() else None
        row_out["escape_s_p90"] = round(float(np.percentile(e[ok], 90)), 2) if ok.any() else None
        if row is not None:
            row_out["unique_poses"] = int(len(np.unique(row[sel])))
        out[name] = row_out
    return out
