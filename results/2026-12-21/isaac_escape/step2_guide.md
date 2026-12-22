# 2단계 안내 메모: 지금 정책(demohistsym)을 창으로 보기

사용자가 한 동작씩 직접 해 보는 단계라, 이 메모는 안내하는 쪽이 쓰는 차례표다. 사용자에게는 한 번에 한 줄씩만 보여 준다.

## 정책과 장면

- 체크포인트: `D:/isaac/runs/store_arena/n26/t_demo_hist_sym/model_2044.pt`(마지막 모델, 116칸 관측). 학습 인자는 같은 폴더 `run_config.json`.
- 관측 공통 인자(이 정책이 116칸을 받으려면 반드시 넣는다):
  `--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4`
- 창으로 보기: `play.py ... --num_envs 1 --episodes 3 --viz newton_gl`(Isaac Lab 창, 로봇 1대). 실행은 `D:\isaac\IsaacLab`에서 venv python으로.

| 장면 | 더하는 `--set` |
|---|---|
| 평소 출발(시연 장면) | `speed_cap_range=0.12,0.12 robot_max=2 robot_min=2 robot_cleaner_prob=1 mover_kinds=person mover_prob=1.0 mover_cross_prob=1.0 obstacle_demo_share=1 obstacle_demo_aisle_prob=1 obstacle_demo_counts=1,1`(d12 `demo1` 칸) |
| 사람이 앞을 건넘 | `speed_cap_range=0.12,0.12 robot_max=0 mover_kinds=person mover_prob=1.0 mover_cross_prob=1.0 obstacle_max=0` |
| 갇힌 자세 출발(진열대 옆, 상자 옆, 금지 구역 안) | 아래 "갇힌 자세에서 기존 정책과 E1 비교" |

## 갇힌 자세에서 기존 정책과 E1 비교 (12-22)

```powershell
D:\isaac\IsaacLab\.venv\Scripts\python.exe C:\Users\pjw\ros2camp\wt\isaac-escape\results\2026-12-21\isaac_escape\step2_compare.py old
D:\isaac\IsaacLab\.venv\Scripts\python.exe C:\Users\pjw\ros2camp\wt\isaac-escape\results\2026-12-21\isaac_escape\step2_compare.py E1
```

- 로봇 1대가 같은 세 자세에서 차례로 출발한다. 다른 자세는 `--rows`로 준다.
- 명령이 스스로 GPU 잠금을 쥔다. 먼저 도는 학습이나 Gazebo가 있으면 그것이 끝난 뒤 창이 뜨고, 보는 동안 다른 작업은 시작하지 않는다.
- 창 없이 같은 설정으로 돌린 결과(12-22 15:26, `esc21/step2_view_old`, `step2_view_E1`). 가지가 바뀐 뒤 17:49에 다시 돌려도(`step2_recheck_*`) 기존 정책은 셋 다 충돌, E1은 셋 다 도착이다:

| 자세(번호) | 기존 정책 | E1 |
|---|---|---|
| 진열대 옆(1153) | 2.7 s에 벽 · 진열대와 충돌 | 4.8 s에 도착 |
| 상자 옆(2150) | 2.8 s에 상자와 충돌 | 9.2 s에 도착 |
| 금지 구역 안(3527) | 2.0 s에 벽 · 진열대와 충돌 | 6.8 s에 도착 |

- 기존 정책의 세 충돌은 모두 **스침**이다: 접촉 센서가 아니라 몸이 물체에 5 mm 안으로 다가가서 충돌로 셌다(`graze_m=0.005`). 화면에서는 닿기 직전에
  에피소드가 끝나고 로봇이 다음 자세로 옮겨 가는 것으로 보인다.
- 보여 주려고 **차이가 나는 자세를 골랐다**. 처음 보는 갇힌 자세 781개 가운데 "기존 정책은 충돌, E1 두 seed는 성공"인 77개에서 뽑은 것이라 평소의 성공률을
  말해 주지 않는다. 전체로는 기존 정책도 781개 가운데 68.2 %를 성공한다(README 3단계).
- 창(`--viz newton_gl`)은 사용자가 12-22 17:55(기존) · 17:57(E1)에 띄워 다 봤다. 결과는 위 표와 같다(`esc21/step2_window_*`).
- **창만으로는 성공과 실패를 알아볼 수 없었다**(사용자). 끝나는 순간 로봇이 다음 자세로 옮겨지고 결과가 화면에 나오지 않는다. 그래서 비교 영상을 따로 만들었다(`esc21/step2_compare.mp4`, 52초).
  왼쪽 기존 정책과 오른쪽 E1이 같은 자세에서 동시에 출발하고, 끝나면 멈춰서 결과를 크게 적고 스친 곳을 확대한다. 마지막 장에 781개 전체의 결과가 있다.
  저장된 자세를 위에서 본 그림으로 다시 그린 것이고 Isaac 카메라 영상이 아니다. 스친 세 번의 마지막 틈은 4.32 · 4.26 · 4.05 mm다(5 mm 안이면 실패).

```bash
R=D:/isaac/runs/store_arena/esc21
python learning/store_arena/compare_video.py --left $R/step2_video_old --right $R/step2_video_E1 --all_left $R/runs/e_old_held \
  --all_right $R/runs/e_E1_s1_held --all_other $R/runs/e_E1_s2_held --out $R/step2_compare.mp4
```

## 코드에서 짚을 곳(지금 가지 `feat/isaac-escape`, 줄 번호는 5a31cc2b9 기준)

| 무엇 | 파일:줄 | 한 줄 설명 |
|---|---|---|
| 관측 순서와 칸 수 | `learning/goal_reach/task_spec.py:239`(`obs_blocks`), `:253`(`obs_dim`), `:266`(`obs_names`) | 라이다 구역 최솟값, 목표 거리 · 방향, 지금 속도, 앞 행동, 라이다 이력, 속도 상한 |
| 관측 만들기 | `learning/goal_reach/task_spec.py:810`(`build_observation`), `learning/store_arena/store_arena_env.py:1079`(`_get_observations`) | 매 제어 주기 텐서로 모음 |
| 행동 → 바퀴 | `learning/goal_reach/task_spec.py:289`(`action_to_target`), `:778`(`twist_to_wheels`), `learning/goal_reach/goal_reach_env.py:212`(`_pre_physics_step`) | 정책 출력 [-1, 1] 두 개를 (v, w)로, 다시 바퀴 속도로 |
| 보상 | `learning/goal_reach/task_spec.py:896`(`compute_reward`: 진행 · 시간 · 도착 · 충돌), `learning/store_arena/store_arena_env.py:1020`(`_get_rewards`: 벽 가까움 · 행동 변화 · w 부호 바뀜 · 사람 · 양보) | |
| 종료 조건 | `learning/goal_reach/task_spec.py:882`(`episode_outcome`: 성공 · 충돌 · 범위 이탈), `learning/store_arena/store_arena_env.py:947`(`_get_dones`: 스침 처리, 시간 초과 나누기) | |
| 시작 자세 | `learning/store_arena/store_arena_env.py:456`(`_reset_idx`) | 3단계에서 갇힌 자세를 넣는 곳 |
