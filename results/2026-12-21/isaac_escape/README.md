# Isaac 학습 과제 (feat/isaac-escape, 2026-12-21 밤 ~)

사용자 지시(12-21 23시)의 7단계 과제를 진행한 기록. 가지 `feat/isaac-escape`는 `integ/real-1218`(5a31cc2b9) 위에 있다.
main 병합 · 팀 저장소 push · 로봇 배포는 하지 않았다.

## 단계별 상태 (12-22 00:2x)

| 단계 | 상태 | 자세히 |
|---|---|---|
| 1. Isaac Sim 창에서 경기장 USD 조립 | 사용자가 12-22에 동작 1부터 다시 함 | 결과 폴더 `learning/isaac_arena/`(비어 있음) |
| 2. Isaac Lab 창에서 지금 정책 보기 | 장면 둘을 화면 없이 미리 돌려 봄. 창으로 보는 것은 사용자와 함께 | `step2_guide.md`, `step2_dry.sh` |
| 3. 막힘 탈출 학습 | 코드 병합(ee8cc442d), 판 전 기준 커밋, 기존 정책 평가 1회 끝(아래), 룰 후진은 고친 뒤 다시 평가 대기, **보상 후보는 사용자가 고름** | `plan_escape.md`, `esc_*.sh`, `esc_judge.py` |
| 4. 사람 속도 관측 학습 | 코드를 이 가지에 병합(72f7ca46d), 고정 사본 `pv21/src_1bcd2cfe5032` 시험 526 통과, 스모크는 3단계 기준 평가 뒤 GPU 대기 | `plan_vel.md` |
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
WSL 프로세스(`wsl_hold.sh`)가 Gazebo와 같은 잠금 둘을 쥔 동안에만 명령이 돈다. 시험은 `learning/gpu_run_test/test_gpu_run.sh`(13개).
12-22 0시 무렵 다른 세션의 Gazebo 판(`agentgz_smoke`)이 잠금을 쥐고 있어, 3단계 기준 평가가 그 판이 끝나기를 기다렸다(00:04에 잡음).
00:16에는 다른 세션의 Gazebo 판이 새로 떠서 다시 기다린다.

잠금 래퍼와 3단계 큐는 Codex 검토 · 고침을 세 번 거쳤다(282e6e928, 1a0ddf70b · eeb090fb5, 87875d8b7). 4차 검토(72f7ca46d..87875d8b7)가
지적한 셋은 직접 확인했고, 규칙(세 번 고친 뒤 남은 결함은 사용자에게 물음)에 따라 고치지 않고 아래에 적는다.

| 지적 | 확인 | 일어나는 때 | 지금 판에 미치는 영향 |
|---|---|---|---|
| `esc_queue.sh`의 건너뛰기 표지(`.done`)가 체크포인트를 경로로만 본다 | 맞음 | 학습 폴더의 모델을 지우고 같은 SHA로 다시 학습하면, 같은 이름의 새 모델에 대한 평가를 옛 결과로 건너뛴다 | 없음(학습은 아직 안 함, `base`는 원본 체크포인트만 씀) |
| `fresh()`가 시각이 미래인 옛 결과 파일을 새 결과로 친다 | 맞음 | 시계를 뒤로 돌렸거나 미래 시각이 붙은 파일이 결과 폴더에 있을 때 | 없음 |
| TERM을 무시해 15 s 뒤에도 도는 명령이 있으면 `gpu_run.sh`는 잠금을 남기고 끝나는데, 그 뒤 WSL 잠금 프로세스가 죽으면 다시 잡지 않는다 | 맞음 | 두 일이 겹칠 때만 | 없음 |

## 3단계 기준 평가 1회차 (12-22 00:04 ~ 00:11, 고정 사본 `esc21/src_282e6e928a26`)

기존 정책(demohistsym `model_2044.pt`), 보류 갇힌 자세 781행(표 `cf09b62788317032`), seed 7. 결과 `D:/isaac/runs/store_arena/esc21/e_old_held`.

| 종류 | 행 | 빠져나옴 E | 충돌 K | 빠져나오기 전 충돌 | 빠져나온 시간 평균 · p90 |
|---|---|---|---|---|---|
| 전체 | 781 | 74.8 % | 31.6 % | 24.8 % | 1.28 s · 2.8 s |
| 진열대 옆 | 219 | 73.5 % | 34.7 % | 26.0 % | 1.56 s · 3.0 s |
| 상자 옆 | 221 | 49.8 % | 57.0 % | 49.3 % | 1.97 s · 4.06 s |
| 금지 구역 안 | 341 | 91.8 % | 13.2 % | 8.2 % | 0.89 s · 1.8 s |

같은 큐의 룰 후진 평가(`--policy rule_backoff`)는 41 s 만에 실패했다. `play.py`가 `rule.step`을 `torch.inference_mode` 안에서,
`rule.reset`을 그 밖에서 부르는데, `reset`이 상태 텐서를 제자리에서 고쳐 PyTorch가 거부했다("Inplace update to inference tensor
outside InferenceMode"). 단위 시험은 inference_mode를 쓰지 않아 잡지 못했다. `reset`을 새 텐서를 만드는 방식으로 고치고 시험을
더했다(9c079f3cd). 기준 평가는 고친 고정 사본 `esc21/src_87875d8b79b8`로 두 정책 모두 `esc21/runs/`에 다시 돌린다. 기존 정책을
다시 돌린 값이 위 표와 같으면, 병합한 4단계 코드가 스위치를 끈 상태에서 3단계 평가를 바꾸지 않았다는 확인도 된다.

## 3 · 4단계 병합 (72f7ca46d)

4단계 가지를 이 가지에 병합했다. 충돌은 `play.py`와 `store_arena_env.py` 다섯 곳이었고, 모두 양쪽을 남겼다(4단계 블록 다음 3단계 블록).
Codex 병합 검토는 둘을 지적했다(갇힌 시작과 S+ 사람을 함께 켜면 S+가 꺼 둔 사람을 다시 켜고, S+ 경로를 갇힌 자세 경로가 덮는다).
지금 판 가운데 둘을 함께 켜는 판은 없지만, 함께 켜면 시작할 때 거부하게 고쳤다(9c079f3cd). 병합 뒤 전체 `learning` 시험은
549 통과, 실패 넷(위에 적은 지도 차이, 병합 전과 같음)이다.

## 4단계에서 알게 된 것

- `integ/real-1218`은 12-14 뒤 `pc/fleet_core/fleet_core/data/fleet_map_v7.yaml`(O 근처 벽 칸, OUT_DOCK, 도킹 자리)을 바꿨다.
  `learning/`은 이 지도를 읽으므로 이 가지 그대로 학습하면 d12와 다른 경기장이 된다. 같은 까닭으로 `learning` 시험 넷이
  5a31cc2b9에서 이미 실패한다(`test_cleaner_spec::test_lap_runs_bay_out_rows_back_bay_in`, `test_demo_layout::test_share_zero_is_the_old_sampler`,
  `test_ghost_spec::test_paired_tee_and_entry_meet_within_the_tolerance`, `test_mover_spec::test_legs_are_free_and_clear_of_start_and_goal[cart]`).
  4단계 고정 사본은 d12 원본 커밋 ec42f744의 트리에 새 `learning/`만 넣어 만든다.
- 사용자가 말한 "feat/agent-recovery의 사람 속도 노드"는 12-21 23시에 그 가지에 없었다. 다른 세션이 `feat/agent-recovery-person-tracks`에서
  등속 칼만 추적(`pode/pode_vision`)으로 만들고 있어, 시뮬의 속도 3칸은 그 코드를 옮겨 쓴다.
- 옮긴 기준은 ce0122630의 `tracks.py`다(시험 fixture가 그 파일과 같음을 diff로 확인). 실물의 나이 규칙(스캔 시각 + 받기까지 늦음 +
  받은 뒤 지난 시간)과, 0.5 s 넘게 갱신이 없는 추적을 snapshot에서 버리는 동작까지 따른다(1bcd2cfe5). 그 뒤 `feat/agent-recovery`
  (12-22 00:11 c26daf65c)의 `tracks.py`는 바뀌지 않았다. `track_node.py`만 늦음이 -0.05 ~ 2.0 s 밖인 프레임 뒤 valid를 끄게 바뀌었는데,
  시뮬의 지연(0.1 ~ 0.4 s)은 그 범위 안이라 결과가 같다.
- 실물 규칙을 따르면 지연이 0.4 s일 때 속도가 유효한 비율이 0.547로 떨어진다(지연 0.1 ~ 0.4 s를 env마다 고르면 0.88). 나이에 지연이
  들어가고 0.5 s가 지나면 추적을 버리므로, 사람 검출이 0.1 s만 끊겨도 추적이 다시 시작되고 유효해지기까지 0.3 s · 5번이 걸린다.
