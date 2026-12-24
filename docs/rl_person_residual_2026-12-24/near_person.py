"""채점 판에서 사람이 가까울 때(로봇 중심과 사람 중심이 0.5 m 안) 로봇의 전진 속도 명령을 규칙과 보정으로 견준다. 판정에는 쓰지 않는다.
쓰는 법: python near_person.py <runs 폴더>. 자세 기록이 남은 512 env의 첫 판만 쓴다."""
import sys
from pathlib import Path

import numpy as np

NEAR_M = 0.5

if __name__ == "__main__":
    print("| 장면 | 방식 | seed | 전진 속도 명령의 평균 | 서거나 물러나라는 명령(0.01 m/s 이하) | 물러나라는 명령 | 0.06 m/s 넘게 나아가라는 명령 |")
    print("|---|---|---|---|---|---|---|")
    for scene in ("carry_along", "clean_along", "carry_xcross", "clean_xcross"):
        for way in ("table", "res"):
            for seed in (11, 12):
                r = np.load(Path(sys.argv[1]) / f"{scene}_{way}_s{seed}" / "rollouts.npz")
                done = r["done"].astype(int)
                first = np.cumsum(done, 0) - done == 0
                gap = np.linalg.norm(r["mover_xy"] - r["xy"][:, :, None], axis=-1)
                v = r["cmd"][..., 0][(np.where(r["mover_on"].astype(bool), gap, np.inf).min(-1) < NEAR_M) & first]
                print(f"| {scene} | {way} | {seed} | {v.mean():+.3f} m/s | {100 * np.mean(v <= 0.01):.0f} % |"
                      f" {100 * np.mean(v < -0.01):.0f} % | {100 * np.mean(v > 0.06):.0f} % |")
