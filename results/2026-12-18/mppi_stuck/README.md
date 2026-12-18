# 운반 로봇 MPPI 갇힘 고치기: Gazebo 결과

- 가지 `fix/mppi-stuck-2026-12-18`(바탕 `integ/real-1217` 65d7ae4a2). 판 전 기준은 [plan.md](plan.md)(7bf884e87, 판을 돌리기 전에 커밋)이고, 결과를 본 뒤 바꾸지 않았다.
- 사용자 결정(12-18 오후): **R 묶음(`MPPI_REGEN=1`)은 돌리지 않음(사용자 결정).** 끈 채로 둔다. P 묶음(`NAV_PROGRESS_S=3.0`)만 판 전 기준으로 판정한다.
- 사용자 결정(12-18 오후, 무효 판이 이어진 뒤): 다른 세션의 CPU 작업이 끝나기를 기다렸다가 P를 두 판만 더 돈다(p_2d 자리 2, p_3 자리 3). 무효여도 다시 돌지 않는다.

## 1. 결론

(두 판이 끝난 뒤 채운다)

## 2. 바꾼 것(41c458810, 기본 끔)

| 스위치 | 로봇에서 바뀌는 것 | 받는 로봇 |
|---|---|---|
| `NAV_PROGRESS_S=<2.0 ~ 10.0>` | `progress_checker`: `SimpleProgressChecker` → `PoseProgressChecker`, `movement_time_allowance` 10.0 → 그 값, `required_movement_angle: 0.5` 더함(제자리 회전도 진행으로 친다) | 운반 로봇만(`CLEANER_NAV=1`이어도 청소 로봇은 안 받음) |
| `MPPI_REGEN=1` | MPPI 블록마다 `regenerate_noises: true` | 운반 로봇만 |

- 길: `robots.sh` → 로봇 `start.sh` → `make_params.py --progress-s` · `--mppi-regen` → `params/nav2_params.yaml` 글을 바꾸고 yaml로 다시 읽어 바뀐 키만 바뀌었는지 스스로 확인한다. 청소 로봇에 주거나 틀린 값을 주면 `start.sh`가 멈추고, `robots.sh`는 ssh 전에 거절한다.
- 시험: `tools/test/test_real_pode.py` 9개(WSL `-k "progress or mppi_regen or mppi_stuck or amcl_alpha"` 29 통과), `test_robots.sh` 72c · 74번(실패 0).
- 시뮬: `gz/sim_mppi.patch`가 `gz.launch.py`에 `transport_nav_after`를 더한다. 덮는 값은 `gz/nav_after.py`가 실물 `make_params.py`의 같은 스위치로 만든 사본 둘의 차이로 만든다. 판마다 `live_params.txt`로 실제로 뜬 값을 확인했다(운반 로봇 PoseProgressChecker 3.0 · 0.5, 청소 로봇 SimpleProgressChecker 10.0).

## 3. 판

| 판 | 자리 | 유효 | 실시간 비 | 접촉 | 격리 · 위반 | 출고 | 주문 평균(s) | 그 자리 3 s 넘게 머묾 | 진행 검사 걸림(pode1 · pode2) |
|---|---|---|---|---|---|---|---|---|---|
| p_1 | 1 | 유효 | 0.982 | 0 | 0 · 0 | 6/6 | 107.2 | 1번 3.6 s(pode2 41.9 s) | 0 · 1 |
| p_2 | 2 | 무효(실시간 비) | 0.803 | 0 | 0 · 0 | 6/6 | 158.4 | 1번 4.6 s(pode2 40.2 s) | 0 · 2 |
| p_2b | 2 | 무효(실시간 비) | 0.716 | 0 | 0 · 0 | 6/6 | 105.5 | 1번 4.7 s(pode2 181.5 s) | 0 · 2 |
| p_2c | 2 | 무효(시작 실패) | - | - | - | - | - | - | - |
| p_2d | 2 | 유효 | 0.999 | 1(pode3 : 진열대 · 벽, 4절 띠 판정) | 0 · 0 | 6/6 | 111.7 | 0번 | 0 · 2 |

(p_3은 끝난 뒤 채운다)

### 무효 판과 까닭

- p_2 · p_2b: 실시간 비가 0.9 아래였다. 그동안 WSL 부하 평균이 5분 16 · 15분 20(코어 16개)이었고, 다른 세션이 WSL에서 `test_robots.sh`를 되풀이해 돌리고(`.../ey/t7.sh green2`, `green3`) Windows에서 `replay_fixes.py --jobs 3`을 돌리고 있었다. 이 판들과 CPU를 나눠 쓴 것으로 본다(추정). 실시간 비 말고는 모두 정상이었지만 판 전 기준대로 판정에 넣지 않고 기록만 한다.
- p_2c: 시작할 때 pode1이 180 s 동안 `LOCALIZING`에서 벗어나지 못해 `wait_ready`가 실패하고 launch 전체가 내려갔다(14:58:12, 주행 전). 이때도 WSL 부하 평균이 14 ~ 18이었다.
- 같은 자리 세 번 무효 규칙으로 `batch.sh`가 멈춰 p_3은 그때 돌지 않았다.

## 4. 사고

- 14:05: Windows 메모리가 모자라자 Claude Code가 배치 셸을 멈췄다. p_1 시나리오는 그 6 s 전에 모니터 PASS로 끝나 있었지만 끝 처리(launch · bag 정지, 판정)가 끊겼다. 남은 Gazebo · launch · bag을 손으로 멈췄는데 녹화기가 끝맺지 못해 bag에 `metadata.yaml`이 없었다. `ros2 bag reindex`로 메타데이터를 다시 만들고(메시지 91,063개), 판정 도구들이 압축 안 된 bag도 읽게 고쳤다(877f33098). 판정에 쓰는 사실(참 자세 · 사건 · 모니터 요약)은 모두 남아 있었다. 판 하나를 도는 동안 WSL이 약 11 GB까지 커지고 Windows 여유 메모리가 5.5 GB까지 내려갔다.
- p_1의 `run.sh` 첫 값 질의는 pode1에서 "Node not found"였다. 다시 물은 값(`live_params2.txt`)으로 확인했고, 그 뒤 판부터는 `run.sh`가 20 s 기다린 뒤 묻고 못 찾으면 다시 묻는다.

## 5. R 묶음

돌리지 않음(사용자 결정, 12-18). `MPPI_REGEN`은 코드에 스위치로만 남고 `real_1217.conf`에는 넣지 않는다. R은 매 제어 주기마다 잡음을 새로 뽑으므로 Pi 4 CPU를 따로 재야 하는데, 그것도 하지 않았다.
