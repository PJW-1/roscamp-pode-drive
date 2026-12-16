# arm_stand_box — 상자 세우기 계산 (강화학습 정책)

누워 있는 상자를 출고 팔(`arm_ship`)로 밀어 세우는 기능의 **계산 코드**입니다. 실물에서 따로 개발한 코드를 팀 프로젝트로 옮긴 1단계입니다.
계획과 실물 성공률은 [개발 요청](../../reports/스프린트_7회차/개발요청.md)에 있습니다.

> **아직 로봇을 움직이지 않습니다.** 카메라를 열거나 로봇에 명령을 보내는 코드는 없습니다. 실행 프로세스(2단계)와 `/arm_ship/stand_box` 서버(3단계)는 다음 단계입니다.

## 1. 구성

| 위치 | 내용 |
|---|---|
| `arm_stand_box/policy/` | 관측 44개 만들기, 정책 실행, 행동 해석 |
| `arm_stand_box/motion/kinematics.py` | 순기구학, IK |
| `arm_stand_box/motion/servo_comp.py` | 관절 오차 보상 B1 |
| `arm_stand_box/motion/step_plan.py` | 한 걸음 계산과 보내기 전 안전 검사. 바깥에서는 `plan_step()`을 부름 |
| `arm_stand_box/vision/markers.py` | 스테레오 영상 한 짝에서 마커 자세 계산 |
| `arm_stand_box/vision/box_tracker.py` | 마커 자세에서 상자 자세 계산 |
| `arm_stand_box/assets/` | 정책 가중치, 기구학 값, 보정 파일 |
| `scripts/` | 개발용: 가중치 · 보정 파일 다시 뽑기, 실물 로그와 대조 |

`plan_step()`의 결과 `status`가 `ok`일 때만 `q_command`를 로봇에 보낼 수 있습니다. 나머지는 보내지 않습니다.

| `status` | 뜻 |
|---|---|
| `ok` | 검사를 모두 통과 |
| `ik_failed` | 목표에 닿는 관절각을 못 찾음. 이번 걸음은 움직이지 않음 |
| `outside_firmware_limits` | 펌웨어 관절 한계 밖. 회차를 끝냄 |
| `step_too_large` | 한 걸음 관절 이동이 한도보다 큼. 회차를 끝냄 |
| `floor_risk` | 작업판에 너무 가까움. 회차를 끝냄 |

## 2. 설치

ROS 시스템 파이썬과 numpy 버전이 달라 **전용 가상환경**을 씁니다. 위치는 자유입니다.

```bash
cd "$IPONIC_REPO/arm/arm_stand_box"
python3 -m venv ~/venv/stand_box
~/venv/stand_box/bin/pip install -r requirements-runtime.txt
```

학습용 패키지(Isaac Sim, rsl_rl)는 필요 없습니다.

## 3. 시험

```bash
cd "$IPONIC_REPO/arm/arm_stand_box"
~/venv/stand_box/bin/pip install pytest==9.2.0      # 처음 한 번
PYTHONPATH=. ~/venv/stand_box/bin/python -m pytest test -q
```

- torch가 없는 환경(`colcon test`, CI)에서는 정책 계산 시험 6건을 건너뛰고, 비전 시험과 가중치 파일 확인만 돕니다. **계산 코드를 고쳤으면 위 명령으로 꼭 돌립니다.**
- `test/data/real_steps.json`은 2026-12-14 실물 두 회차(성공 1 · 실패 1)의 기록입니다. 같은 입력에서 같은 명령이 나오는지 봅니다.

실물 로그 전체와 대조하기(로그가 있는 PC에서만, 로봇과 통신하지 않음):

```bash
PYTHONPATH=. ~/venv/stand_box/bin/python scripts/check_against_logs.py ~/jetcobot_rl_real/logs
```

## 4. 가중치와 보정 파일

| 파일 | 내용 | 다시 만들어야 할 때 |
|---|---|---|
| `models/ep20s_actor.pt` | 정책 ep20s의 실행용 부분(약 0.6 MB). 원본에서 학습용 값만 뺌 | 정책을 바꿀 때 |
| `models/manifest.json` | 가중치의 SHA-256과 원본 정보. 값이 다르면 실행을 거부함 | 위와 같음 |
| `kinematics/jetcobot_arm.json` | 관절 프레임과 한계 | 팔 모델이 바뀔 때 |
| `calibration/servo_comp_v2.json` · `servo_comp_j3.json` | 관절 보상 계수. **이 팔 한 대에서 잰 값** | 팔이나 서보를 바꿀 때 |
| `calibration/stereo_1280.npz` | 스테레오 카메라 보정(1280 × 720) | 카메라를 바꾸거나 두 카메라 사이가 움직였을 때 |
| `calibration/registration.json` | 작업판과 로봇 베이스의 위치 관계, 상자 마커 위치 | 카메라가 아니라 **바닥 마커 · 작업판 · 로봇 베이스**가 움직였을 때, 상자 마커를 다시 붙였을 때 |

파일을 다시 뽑는 방법은 `scripts/export_assets.py` 머리말에 있습니다.

## 5. 지켜야 할 것

- 정책, IK, 보상, 비전 계산과 안전 검사 값은 실물에서 확인한 그대로입니다. 바꾸면 실물 시험을 다시 해야 합니다.
- `StepParams` 기본값은 실물에서 가장 많이 시험한 조건(이동 1.5배, B1 보상)입니다.
- 60 × 80 × 35 mm 상자와 등록된 ArUco 마커(4×4, 22 mm)를 전제로 합니다.
