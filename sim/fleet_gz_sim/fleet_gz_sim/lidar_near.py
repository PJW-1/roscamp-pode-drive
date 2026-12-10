"""시뮬 전용 라이다 근거리 바꾸기: Gazebo의 정확한 거리를 실물 pode2처럼 눌러(멀게) 읽게 한다.
실물 측정(12-10): 실제 0.066 → 0.0848, 0.076 → 0.0872, 0.086 → 0.0889 m.
"""
from __future__ import annotations

import numpy as np

# 실제 거리 → 실물이 읽는 거리. 마지막 점은 0.09에서 값이 튀지 않게 잇는 끝(정해지지 않은 구간)
TRUE_M = (0.066, 0.076, 0.086, 0.090)
READ_M = (0.0848, 0.0872, 0.0889, 0.090)
NEAR_M = TRUE_M[-1]  # 이보다 가까운 값만 바꾼다


def press(ranges, range_min: float = 0.0) -> np.ndarray:
    """거리 배열을 바꾼 새 float32 배열. 유한하고 range_min 이상, NEAR_M 미만인 값만 바꾼다."""
    out = np.array(ranges, dtype=np.float32)
    with np.errstate(invalid="ignore"):
        near = np.isfinite(out) & (out >= range_min) & (out < NEAR_M)
    # 첫 점 밑은 np.interp가 첫 읽기 값(0.0848)으로 둔다
    out[near] = np.interp(out[near].astype(np.float64), TRUE_M, READ_M)
    return out
