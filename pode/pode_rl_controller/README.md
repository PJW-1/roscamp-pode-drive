# pode_rl_controller

학습한 주행 정책(ONNX)을 Nav2 controller로 돌리는 플러그인 `pode_rl_controller::FollowPathRL`이다. 기본 주행에는 쓰이지 않는다. RL을 고를 때만 Nav2 설정에 들어간다.

| 파일 | 하는 일 |
|---|---|
| `policies/store_arena_demohistsym/` | 정책 파일 `policy.onnx`와 명세 `policy_spec.json`(입력 116개, 최고 속도 0.12 m/s, 앞보기 0.40 m) |
| `src/follow_path_rl.cpp` | 플러그인: 라이다와 경로를 읽어 정책을 부르고 속도 · 가속 상한을 건다. goal 허용 거리 안에서는 제자리에서 끝 방향을 맞춘다 |
| `src/observation.cpp` | 라이다 스캔을 정책 입력으로, 정책 출력을 (v, w)로 바꾼다 |
| `src/policy_spec.cpp`, `src/onnx_policy.cpp` | 명세 읽기와 검사, ONNX Runtime 실행(CPU, 스레드 1개) |
| `src/closing_guard.cpp` | 다가오는 것 앞에서 전진만 멈추는 옵션(기본 끔) |
| `test/` | 학습 코드가 낸 값과 같은지 보는 gtest와 그 기대값 |

## 빌드

`onnxruntime_vendor`가 있어야 한다. 없으면 이 패키지는 경고만 내고 빈 채로 넘어가며, 다른 패키지 빌드는 그대로 된다.

```bash
sudo apt install ros-jazzy-onnxruntime-vendor ros-jazzy-nav2-rotation-shim-controller
colcon build --packages-up-to pode_rl_controller
colcon test --packages-select pode_rl_controller --event-handlers console_direct+
```

경고를 본 뒤에 설치했으면 `--cmake-force-configure`를 붙여 다시 빌드한다.

## 파라미터

RL을 켜는 설정은 `sim/fleet_gz_sim/nav_overrides/follow_path_rl_demohistsym.yaml` 하나이고 시뮬과 실물이 같이 쓴다. controller 둘을 더한다.

- `FollowPathRL`: RotationShim으로 감싼 정책. 45°보다 틀어지면 제자리에서 먼저 돈다. 이것을 쓴다.
- `FollowPathRLAlone`: 감싸지 않은 같은 정책(비교용).

아래 옵션은 모두 기본 꺼짐이고, 꺼 두면 명령이 바뀌지 않는다. 실물에서 켜 본 적은 없다.

| 파라미터 | 끔 | 뜻 |
|---|---|---|
| `max_linear_vel` | 0.0 | 속도 상한(m/s). 0이면 `nav_speed.yaml`의 값 |
| `ema_alpha_v`, `ema_alpha_w` | 1.0 | 정책 출력 평활. (0, 1] |
| `rear_stop_range`, `rear_half_width_deg` | 0.0, 30.0 | 바로 뒤가 이 거리(m)보다 가까우면 후진하지 않는다 |
| `scan_mask_deg` | `[]` | 몸이 보이는 각도 범위 `[lo, hi, ...]`(도, base 기준)를 "돌아온 것 없음"으로 본다 |
| `scan_mask_fill` | false | 가림이 통째로 비운 10° 칸을 이웃 칸 값으로 채운다. `scan_mask_deg`가 있어야 한다. 채우지 않고 칸을 통째로 가리면 정책이 나빠진다 |
| `closing_stop_range` | 0.0 | 앞에서 다가오는 것이 이 거리(m) 안이면 전진만 멈춘다. 나머지 `closing_*`는 `closing_guard.hpp`에 있다 |

## 한계

- 앞을 가로질러 건너는 사람 앞에서 스스로 서지 않는다.
- 정책 속도와 `nav_speed.yaml`이 다르면 학습 범위(0.08 ~ 0.16 m/s) 밖일 때 오류를 찍고 상한으로 자른다.
