"""leave_time.py: 끝난 스텝의 자세는 세고(옮기기 전 자세), 끝난 스텝의 속도 명령은 빼는지. Isaac 불필요."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import leave_time as lt


def test_the_last_step_counts_for_the_distance_but_not_for_the_command(tmp_path):
    n, dt, v = 60, 0.05, 0.1
    hold, done = np.zeros((n, 2), bool), np.zeros((n, 2), bool)
    hold[:10] = True  # 0.5 s 세움, 마지막 세운 스텝 9
    x = np.repeat((np.maximum(np.arange(n) - 9, 0) * v * dt)[:, None], 2, 1)
    cmd = np.zeros((n, 2, 2))
    cmd[10:, :, 0] = v
    for e, end in enumerate((41, 39)):  # 0.16 m 에 막 닿은 스텝에서 끝남, 0.15 m 에서 끝남
        done[end, e], cmd[end, e, 0] = True, 0.0  # 끝난 스텝의 명령은 초기화된 값
    pose = np.stack((x, np.zeros_like(x), np.zeros_like(x)), -1)
    np.savez(tmp_path / "rollouts.npz", dt=dt, blocked=hold, done=done, cmd=cmd, pose=pose)
    np.savez(tmp_path / "episodes.npz", env=[1, 0], code=[1, 1], keys=["success", "collision"], hit_kind=[0, 0], hit_kinds=["mover"])
    r = lt.leave(str(tmp_path))["person"]
    assert r["n"] == 2 and r["never"] == 1
    np.testing.assert_allclose(r["go_s"], [1.6])
    np.testing.assert_allclose(r["v"], [v, v])
