# 비전 감지 결과 형식 (RL 관측 V용, 2026-12-02 초안)

계획: 「RL + 비전 결합 학습 계획 (2026-12-01)」 6절(관측 블록 V, Isaac 잡음 모델), N절(비전 담당에게 요청할 것).

이 문서는 비전 감지 결과를 내는 세 곳이 같은 뜻의 값을 내도록 형식을 정한다.

| 내는 곳 | 지금 | 이 형식으로 바꾸는 때 |
|---|---|---|
| Isaac 잡음 모델 (`learning/`) | 없음 | D단계(이 브랜치) |
| Gazebo 비전 대역 (TT-55) | `pode_avoidance/vision_stand_in.py`가 상자 점구름(`vision_obstacles`)만 낸다. 종류 · 지연 · 놓침이 없다 | E단계. `pode_avoidance`는 건드리지 않으므로 새 노드로 만든다 |
| 실물 비전 노드 (팀 저장소, 비전 담당) | 각도 · 거리 · 점을 따로 내고 종류는 로그에만 찍는다(계획 6-1절) | 비전 담당이 N-1 변경을 넣은 뒤. 요청문 초안은 6절 |

## 1. 논리 형식 (세 곳 공통)

목표는 하나다. 내는 쪽이 목표를 고르고, 받는 쪽(RL 관측)은 고르지 않는다.

| 필드 | 뜻 | 단위 · 범위 |
|---|---|---|
| `status` | `TARGET`(목표 있음), `NONE`(화각 안에 물체 없음), `UNCLASSIFIED`(라이다 물체는 있는데 종류를 못 붙임), `CAMERA_LOST`(카메라 영상이 끊김) | 넷 중 하나 |
| `kind` | `person`, `cart`, `amr_pode` | `status = TARGET`일 때만 뜻이 있다 |
| `score` | 종류의 신뢰도 | 0~1. RL 관측에는 넣지 않고 기록용이다 |
| `distance_m` | 로봇 기준 좌표계(`base_footprint`) 원점에서 목표의 가장 가까운 표면 점까지 수평 거리 | m, 0 이상 |
| `bearing_rad` | 로봇 기준 좌표계(`base_footprint`)에서 목표 방향. 앞이 0, **왼쪽이 +**(REP-103) | rad, (−π, π] |
| `stamp` | **촬영 시각**(카메라 프레임을 찍은 시각). 발행 시각이 아니다 | ROS 시각 |

- 목표 고르기 규칙은 팀 노드 규칙을 따른다: 화각 안에서 가장 가까운 물체를 고르고, 새 물체가 0.07 m 넘게 가깝지 않으면 이전 목표를 유지한다.
- 팀 토픽 `/yolo/target_angle`은 오른쪽이 +다. 이 형식은 왼쪽이 +이므로, 팀 노드가 이 형식으로 내기 전까지는 우리 쪽 어댑터가 부호를 바꾼다.
- 정적 상자는 `cart`로 둔다(시연의 정적 장애물은 카트다).

## 2. ROS 메시지 (Gazebo 대역과 실물)

후보 형식은 표준 메시지 `vision_msgs/Detection3DArray`다. 새 interface 패키지 없이 바로 쓸 수 있고, WSL의 ROS Jazzy에 `vision_msgs`가 깔려 있다. 팀 interfaces에 새 메시지를 만들지는 비전 담당과 정한다(N-1). 정하기 전까지 우리 코드는 아래 대응만 쓴다.

| 논리 필드 | 메시지 자리 |
|---|---|
| `stamp` | `header.stamp` (촬영 시각) |
| 기준 좌표계 | `header.frame_id` = `base_footprint`. namespace 접두어를 붙이지 않는다. 로봇별 TF는 namespace가 붙은 `/tf` 토픽으로 나뉘고, 프레임 이름은 Nav2의 `robot_base_frame`과 같다 |
| `status = NONE` | `detections`가 비어 있다 |
| `status = TARGET` | `detections[0].results[0].hypothesis.class_id` ∈ {`person`, `cart`, `amr_pode`}, `score`는 같은 자리의 `score` |
| `status = UNCLASSIFIED` | `class_id` = `unknown` |
| `status = CAMERA_LOST` | `class_id` = `camera_lost`, 위치는 0 |
| `distance_m`, `bearing_rad` | `detections[0].bbox.center.position`(목표의 가장 가까운 표면 점, `base_footprint` 좌표). 거리 = hypot(x, y), 방위 = atan2(y, x) |

- 토픽 이름은 가칭 `/<ns>/vision/target`이다. 받는 쪽은 파라미터로 바꿀 수 있게 한다.
- 실물 Pi에 `ros-jazzy-vision-msgs`가 깔려 있는지는 확인하지 않았다. RL 실물 배포는 보류 중이라 지금 확인할 일은 아니다.

## 3. 받는 쪽 규칙: 관측 블록 V (8칸)

Isaac 관측 조립과 C++ 플러그인이 같은 규칙을 쓴다. 블록 이름은 `vision`, 칸 이름은 아래 순서다. 같은 사례 묶음이 `pode/pode_rl_controller/test/fixtures/vision/vision_cases.json`에 있고, Python 시험과 C++ 시험이 모두 이 파일을 읽는다.

| 칸 | 이름 | 값 |
|---|---|---|
| 1 | `vision_has` | 붙잡은 목표가 있으면 1 |
| 2~4 | `vision_person`, `vision_cart`, `vision_robot` | 종류 one-hot |
| 5 | `vision_dist` | `distance_m` / 2 m, [0, 1]로 자름 |
| 6~7 | `vision_sin`, `vision_cos` | sin(`bearing_rad`), cos(`bearing_rad`) |
| 8 | `vision_age` | 나이 / 0.5 s. 나이 = 지금 − 붙잡은 목표의 `stamp` |

- **붙잡은 목표**는 마지막으로 받은 `TARGET`이다. 받는 쪽은 상태별로 이렇게 한다.
  - `TARGET`: 붙잡은 목표를 바꾼다.
  - `NONE`: 붙잡은 목표를 버린다. 8칸 모두 0이다.
  - `UNCLASSIFIED`, `CAMERA_LOST`, 메시지 없음: 붙잡은 목표를 그대로 두고 나이만 늘어난다. Isaac의 "놓침"(물체는 있는데 그 프레임에 탐지 못 함)과 같은 뜻이다.
- `NONE`은 화각 · 거리 범위 안에 가려지지 않은 물체가 하나도 없을 때만 낸다. 놓침에는 `NONE`을 내지 않는다. 놓친 프레임에는 아무것도 내지 않거나 `UNCLASSIFIED`를 낸다.
- 나이가 0.5 s보다 크면(같으면 아직 유효) 8칸 모두 0이다.
- 거울(좌우 대칭 증강)에서는 `vision_sin`만 부호를 바꾸고 나머지 일곱 칸은 그대로 둔다.
- 순서: actor 관측의 끝(`intent` 블록 뒤), critic 특권 관측의 앞이다. C++ `kBlockOrder`는 `prev_action`, `lidar_history`, `speed_cap`, `intent`, `vision`이 된다.

## 4. 시각 처리

- Isaac: 참값을 지연 버퍼에 쌓고 env마다 뽑은 지연(계획 6-3절 U(0.1, 0.4) s)만큼 늦게 꺼낸다. 꺼낸 탐지의 `stamp`는 그 참값의 시각이다. 그래서 나이는 지연을 포함한다.
- C++ 플러그인: 파라미터로 두 방식을 고른다.
  - `header`: 나이 = 지금 − `header.stamp`. N-1의 촬영 시각 stamp가 들어온 뒤에 쓴다.
  - `receipt`(기본값): 나이 = (지금 − 받은 시각) + 고정 지연 0.2 s. 받은 시각은 **지금 붙잡고 있는 `TARGET` 메시지를 받은 시각**이다. `UNCLASSIFIED` · `CAMERA_LOST` 메시지를 받아도 바뀌지 않는다(그래야 오래된 목표가 0.5 s 뒤에 만료된다). 지금 팀 노드의 stamp는 발행 시각이라 `header` 방식이면 나이를 짧게 잡는다.
  - `header` 방식의 나이도 붙잡은 `TARGET`의 `header.stamp`로 잰다.
- 지금 시각과 받은 시각은 같은 시계(노드 시계, 시뮬에서는 `use_sim_time`)를 쓴다.

## 5. 내는 쪽별 할 일

| 내는 곳 | 할 일 | 언제 |
|---|---|---|
| Isaac | 계획 6-3절 잡음 모델(화각, 거리 범위, 가림, 지연, 탐지 주기, 놓침, 오분류, 방위 · 거리 잡음)로 위 논리 형식을 만든다. 놓침은 그 프레임에 아무것도 내지 않는 것이다(`NONE` 아님, 3절). 비전 난수는 따로 된 생성기를 쓴다 | D단계 |
| Gazebo 대역 (TT-55) | 참값 위치와 종류로 같은 잡음 모델을 돌려 `Detection3DArray`를 내는 새 노드. `pode_avoidance`는 바꾸지 않는다 | E단계(D단계 판정이 "도움이 된다"일 때만) |
| 실물 | 비전 담당의 N-1 변경 | 비전 담당 일정 |

## 6. 비전 담당(한준규 님)에게 보낼 요청문 초안 (N-1)

아직 보내지 않았다. 팀 저장소와 Confluence에는 손대지 않았다. 보낼지는 사용자가 정한다.

> 준규 님, 주행 RL 쪽에서 비전 결과를 관측으로 쓰려고 합니다. 지금 `sensor_fusion_avoid_learn_fleet.py`(PR #22)는 각도 · 거리 · 점을 따로 내고, 종류(person / cart / amr_pode)는 로그에만 찍혀서 RL이 받을 수가 없습니다. 아래 네 가지를 부탁드려도 될까요?
>
> 1. 고른 목표 하나의 종류와 신뢰도를 토픽으로 내 주세요. 여러 물체는 필요 없고, 지금처럼 가장 가까운 목표 하나면 됩니다.
> 2. 종류 · 신뢰도 · 거리 · 각도 · 시각을 한 메시지에 담아 주세요. 토픽이 나뉘면 받는 쪽에서 짝을 맞출 수 없습니다. 형식은 표준 `vision_msgs/Detection3DArray`를 제안드립니다(대응표 첨부). 팀 interfaces에 새 메시지를 만드는 편이 낫다면 그렇게 맞추겠습니다.
> 3. stamp에는 발행 시각 대신 카메라 프레임을 찍은 시각을 넣어 주세요. 지연을 보정하고 라이다와 시각을 맞추는 데 씁니다.
> 4. "목표 없음", "라이다 물체인데 분류 못 함", "카메라 끊김"을 구분해 주세요. 지금은 무효일 때 거리 0.0이 한 번 나가서 세 경우가 섞입니다.
>
> 함께 알려 주시면 학습의 잡음 가정을 실제 값으로 바꿀 수 있습니다: 촬영 → 발행 지연과 실제 fps, 핑키 쪽 영상 송신 설정, 학습에 쓰지 않은 시험셋의 혼동행렬, 화각(설정 62°와 보정 파일 계산 약 59.4° 중 어느 쪽인지), 짧은 bag 하나.
>
> 대응표와 받는 쪽 규칙은 pode-drive `docs/rl_vision_detection_format_2026-12-02.md`에 있습니다. 급한 일은 아니고, RL 쪽은 Isaac에서 비전 관측이 실제로 도움이 되는지 먼저 확인한 뒤 실물 연결을 진행합니다.

## 7. 정하지 않은 것

- 메시지를 표준 `vision_msgs`로 할지 팀 interfaces로 할지(비전 담당과).
- 팀 노드가 `UNCLASSIFIED`일 때 지금 무엇을 내는지(코드를 더 읽어 확인해야 함).
- 실물 지연 · fps · 혼동행렬(N-2). 그 전까지 Isaac은 계획 6-3절의 가정 범위를 쓴다.
