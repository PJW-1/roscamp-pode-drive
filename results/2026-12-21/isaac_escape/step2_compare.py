"""2단계: 기존 정책과 막힘 탈출 정책 E1 을 같은 갇힌 자세에서 Isaac Lab 창으로 본다 (로봇 1대, 실제 속도).

사용 (PowerShell):
  D:\\isaac\\IsaacLab\\.venv\\Scripts\\python.exe <이 파일> old     기존 정책 (demohistsym)
  D:\\isaac\\IsaacLab\\.venv\\Scripts\\python.exe <이 파일> E1      막힘 탈출을 배운 정책
  --rows 1153,2150 볼 자세의 번호 (기본: 아래 ROWS)
  --headless       창 없이 결과만 (미리 확인할 때)
창은 GPU 잠금을 쥐고 띄운다: 먼저 도는 학습이나 Gazebo 가 있으면 그것이 끝난 뒤 뜨고, 보는 동안 다른 작업이 시작하지 않는다.
"""

import argparse
import os
import subprocess
import sys

RUNS = "D:/isaac/runs/store_arena"
MODEL = {"old": f"{RUNS}/n26/t_demo_hist_sym/model_2044.pt", "E1": f"{RUNS}/esc21/runs/t_esc_E1_s1/model_2343.pt"}
ROWS = "1153,2150,3527"  # 진열대 옆, 상자 옆, 금지 구역 안 (기존 정책은 2 ~ 3 s 만에 부딪히고 E1 은 10 s 안에 도착)
OBS = "prev_action_obs=1 critic_privileged=1 speed_cap_obs=1 lidar_frames=3 lidar_stride_steps=4"
# 3단계 평가 (esc21 e_*_held) 와 같은 장면 인자: 다르면 자세 표가 달라져 번호가 안 맞음
SCENE = ("speed_cap_range=0.12,0.12 robot_max=2 robot_priority_prob=0.5 obstacle_demo_share=0.5 "
         "stuck_start_prob=1 stuck_set=heldout stuck_eval=1")


GIT_BASH = "C:/Program Files/Git/bin/bash.exe"  # PATH 의 bash 는 WSL 것일 수 있음


def locked(cmd, here):
    """무거운 작업 잠금 (learning/gpu_run.sh) 을 쥐고 도는 명령."""
    wrap = os.path.normpath(os.path.join(here, "..", "..", "..", "learning", "gpu_run.sh"))
    return [GIT_BASH, *(str(c).replace("\\", "/") for c in (wrap, "step 2 window (user)", *cmd))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("policy", choices=MODEL)
    ap.add_argument("--rows", default=ROWS)
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--num_envs", type=int, default=1)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    n = len(a.rows.split(","))
    here = os.path.dirname(os.path.abspath(__file__))
    play = os.path.normpath(os.path.join(here, "..", "..", "..", "learning", "store_arena", "play.py"))
    out = a.out or f"{RUNS}/esc21/step2_{'headless' if a.headless else 'window'}_{a.policy}"
    cmd = [sys.executable, play, "--checkpoint", MODEL[a.policy], "--out", out, "--num_envs", str(a.num_envs),
           "--episodes", str(-(-n // a.num_envs)), "--seed", "7", "--viz", "none" if a.headless else "newton_gl"]
    cmd += [] if a.headless else ["--pace"]
    for s in (*OBS.split(), *SCENE.split(), f"stuck_rows={a.rows}"):
        cmd += ["--set", s]
    env = dict(os.environ, PYTHONUTF8="1", OMNI_KIT_ACCEPT_EULA="YES", PXR_WORK_THREAD_LIMIT="1")
    if not a.headless:
        cmd = locked(cmd, here)
        print("GPU 잠금을 기다립니다. 다른 작업이 없으면 1분쯤 뒤에 창이 뜹니다.", flush=True)
    return subprocess.call(cmd, env=env, cwd="D:/isaac/IsaacLab")


if __name__ == "__main__":
    sys.exit(main())
