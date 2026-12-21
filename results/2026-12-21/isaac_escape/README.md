# Isaac 학습 과제 (feat/isaac-escape, 2026-12-21 밤 ~)

사용자 지시(12-21 23시)의 7단계 과제를 진행한 기록. 가지 `feat/isaac-escape`는 `integ/real-1218`(5a31cc2b9) 위에 있다.
main 병합 · 팀 저장소 push · 로봇 배포는 하지 않았다.

## 단계별 상태 (12-22 00:1x)

| 단계 | 상태 | 자세히 |
|---|---|---|
| 1. Isaac Sim 창에서 경기장 USD 조립 | 사용자가 12-22에 동작 1부터 다시 함 | 결과 폴더 `learning/isaac_arena/`(비어 있음) |
| 2. Isaac Lab 창에서 지금 정책 보기 | 장면 둘을 화면 없이 미리 돌려 봄. 창으로 보는 것은 사용자와 함께 | `step2_guide.md`, `step2_dry.sh` |
| 3. 막힘 탈출 학습 | 코드 병합(ee8cc442d), 판 전 기준 커밋, 기존 정책 · 룰 후진 평가 대기, **보상 후보는 사용자가 고름** | `plan_escape.md`, `esc_*.sh`, `esc_judge.py` |
| 4. 사람 속도 관측 학습 | 코드는 `feat/isaac-escape-s4`(병합 전, 실물 칼만 추적과 맞추는 중), 판 전 기준 커밋 | `plan_vel.md` |
| 5. 3 · 4 공통 | 기준은 판 전에 커밋함 | |
| 6. Isaac Sim 에이전트 복구 장면 | 첫 일인 Windows Isaac Sim ↔ WSL ROS 2 연결 확인 통과 | `learning/isaac_ros2/README.md` |
| 7. 실물 | 합격한 정책이 생긴 뒤 | |

## 2단계 미리 돌리기 (12-21 23:47 ~ 23:53, demohistsym `model_2044.pt`, 64 env, 에피소드 1개, 지금 가지의 지도)

| 장면 | 성공 | 충돌 | 시간 초과 | 걸린 시간 |
|---|---|---|---|---|
| 시연 장면(d12 `demo1` 칸 인자) | 60.9 % | 35.9 % (64판 중 22판은 스침만) | 3.1 % | 281 s |
| 사람이 앞을 건넘(상자 없음) | 93.8 % | 6.3 % | 0 % | 49 s |

결과 `D:/isaac/runs/store_arena/esc21/step2_dry_{demo1,cross}`.

## GPU 잠금

`C:/Users/pjw/ros2camp/.heavy_run.lock`은 12-14부터 WSL Gazebo 판이 flock으로 쥐는 빈 파일이다. 그래서 `run_train.sh`와 d12 큐의
`mkdir` 잠금은 영영 잡히지 않는다(같은 이름의 파일이 있어 mkdir가 늘 실패한다). Isaac GPU 작업은 `learning/gpu_run.sh`로 감싸 돌린다.
WSL 프로세스(`wsl_hold.sh`)가 Gazebo와 같은 잠금 둘을 쥔 동안에만 명령이 돈다. 시험은 `learning/gpu_run_test/test_gpu_run.sh`(11개).
12-22 0시 무렵 다른 세션의 Gazebo 판(`agentgz_smoke`)이 잠금을 쥐고 있어, 3단계 기준 평가가 그 판이 끝나기를 기다렸다.

## 4단계에서 알게 된 것

- `integ/real-1218`은 12-14 뒤 `pc/fleet_core/fleet_core/data/fleet_map_v7.yaml`(O 근처 벽 칸, OUT_DOCK, 도킹 자리)을 바꿨다.
  `learning/`은 이 지도를 읽으므로 이 가지 그대로 학습하면 d12와 다른 경기장이 된다. 같은 까닭으로 `learning` 시험 넷이
  5a31cc2b9에서 이미 실패한다(`test_cleaner_spec::test_lap_runs_bay_out_rows_back_bay_in`, `test_demo_layout::test_share_zero_is_the_old_sampler`,
  `test_ghost_spec::test_paired_tee_and_entry_meet_within_the_tolerance`, `test_mover_spec::test_legs_are_free_and_clear_of_start_and_goal[cart]`).
  4단계 고정 사본은 d12 원본 커밋 ec42f744의 트리에 새 `learning/`만 넣어 만든다.
- 사용자가 말한 "feat/agent-recovery의 사람 속도 노드"는 12-21 23시에 그 가지에 없었다. 다른 세션이 `feat/agent-recovery-person-tracks`에서
  등속 칼만 추적(`pode/pode_vision`)으로 만들고 있어, 시뮬의 속도 3칸은 그 코드를 옮겨 쓴다.
