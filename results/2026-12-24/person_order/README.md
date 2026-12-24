# 사람 비키기(person_dodge) 주문 판 도구

로봇 3대(pode1 · pode2 운반, pode3 청소)와 관제 · 주문이 함께 도는 Gazebo 판을 한 판 돌리고 셈까지 하는 도구다. 주문 6개, 청소 2바퀴, 통로마다 상자 하나(가운데 통로 · 남쪽 통로 · 마당), 남쪽 진열대 틈을 0.06 m/s로 오가는 사람 모형 하나다. AI 관제 모델은 부르지 않는다. 바탕은 `results/2026-12-23/closing_guard/gz/order/`의 도구다.

## 이 판에서 보는 것 (돌리기 전에 정함, 2026-12-24)

사용자 지시(12-24 11:15)는 규칙을 켜고 관제를 붙인 주문 판 **1판**이다. 한 판으로는 "좋다 · 나쁘다"나 충돌률을 말할 수 없다. 이 판은 옮긴 코드가 관제 · 주문과 함께 끝까지 도는지를 보는 판이고, 아래를 모두 채우면 "한 판에서 끝까지 됐다", 하나라도 어기면 "안 됐다"와 어긴 줄을 적는다. 돌린 뒤에는 이 표를 고치지 않는다.

| 번호 | 볼 것 | 채우는 조건 |
|---|---|---|
| 1 | 사람과 닿음 | 세 로봇 모두 `person_near.touches` 0 |
| 2 | 벽 · 진열대 · 상자 · 로봇끼리 닿음 | `contacts`가 빔 |
| 3 | 격리 | `isolated` 0 |
| 4 | 주문 | 6개 모두 출고 |
| 5 | 청소 | 2바퀴를 마침(줄을 건너뛰거나 미룬 수는 따로 적음) |
| 6 | 회피가 실제로 켜졌는지 | `dodges.n`의 합이 1 이상 |
| 7 | 3 s를 관제가 다시 세지 않는지 | 넘김이 있으면 0.5 s 넘게 이어진 넘김마다 관제의 첫 사건이 1.5 s 안. 넘김이 없으면 "이 판에서는 못 봄"으로 적고 어긴 것으로 세지 않음 |

- 무효: `valid`가 거짓(실시간 비 0.9 미만, 켠 값이 안 뜸, 사람 · 검출 · 참 자세 기록이 끊김)이거나 메모리 · 시간 상한으로 멈춘 판. 까닭을 적고 한 번만 다시 돈다. 두 번째도 무효면 거기서 멈추고 적는다. 무효 판에서 닿거나 격리된 것도 적는다.
- **첫 판 `dodge_1`(2026-12-24 13:42 ~ 13:46)은 무효다.** 관제가 비상정지 값(`/safety/estop`)을 받지 못해 지시를 하나도 내지 않았고(`ESTOP_WAIT`), 로봇은 한 번도
  움직이지 않았다. `run.sh`가 시뮬용 비상정지 대역(`estop_stub`)을 켜지 않은 탓이고 로봇 코드와는 상관이 없다. 손으로 멈추고 인자를 더해 `dodge_2`로 다시 돈다.
  위의 "한 번만 다시"를 이것으로 썼다.
- 끈 판(`PERSON_DODGE=0`)은 돌리지 않으므로 지금 방식보다 나은지는 이 판으로 말하지 못한다.
- 주문 시간, 로봇마다 대응별 수, 지점 쥐기, AMCL 오차는 기록만 한다.

## 쓰는 법 (WSL)

```bash
bash build.sh <커밋>          # ~/gg_build/person_dodge_1224/src에 빌드. 폴더가 이미 있으면 멈춘다
bash run.sh <판 이름>         # 한 판. 창을 보려면 뒤에 view
bash collect.sh <판 이름>     # 판 기록을 이 폴더의 out/<판 이름>/으로 베낀다
```

`build.sh`와 `run.sh`는 무거운 작업 잠금 둘이 빌 때까지 기다린다. 다른 Gazebo가 돌고 있으면 멈춘다.

| 환경 값 | 기본값 | 뜻 |
|---|---|---|
| `PERSON_DODGE` | 1 | 1이면 로봇의 `person_dodge`와 관제의 `yield_takes_nodes`를 켠다. 0이면 비전 연결만 켠다(지금 실물 동작) |
| `LAYOUT` | 1 | 상자 자리 번호(1 ~ 5) |
| `PD_DOMAIN` | 75 | ROS 도메인 |
| `PD_WALL_LIMIT_S` | 2400 | 판의 시간 상한(초, 벽시계) |
| `SRC` | `~/gg_build/person_dodge_1224/src` | 돌릴 빌드 |
| `GZ_OUT` | `~/gz_runs/person_dodge_1224/order` | 판 폴더가 생기는 곳 |

`PERSON_DODGE=1`인데 만들어진 `fleet_params.yaml`에 `yield_takes_nodes: true`가 없으면 시작하지 않는다. 남은 메모리가 1800 MB보다 적어지면 판을 멈춘다. 끝낼 때는 이 판이 띄운 프로세스만 멈춘다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `build.sh` | 정한 커밋을 풀어 빌드한다 |
| `run.sh` | Gazebo · 관제 · 녹화 · 상자 · 사람 · 검출 대역 · 모니터를 띄우고, 끝나면 `judge.py` · `items.py` · `waste.py`를 돌린다 |
| `layout.py`, `obstacles.yaml` | 상자 자리. `layout.py --check`는 통로에 남는 폭을 잰다 |
| `place.py` | 상자를 Gazebo에 놓는다 |
| `person.py` | 사람 모형을 움직이고 자리를 `/sim/person_markers`와 `person.csv`로 낸다. `--check`는 길이 상자 · 진열대와 겹치지 않는지 본다 |
| `gz_v7_6.yaml`, `monitor_laps.py` | 주문 6개 시나리오와, 청소 2바퀴까지 기다리는 모니터 |
| `nav_values.py`, `nav_after.py` | 실물 프로필의 Nav2 값을 시뮬에 덮을 yaml로 만든다 |
| `judge.py` | 한 판의 셈. `verdict.json`과 `legs.csv`를 쓴다 |
| `person_sums.py` | `judge.py`가 부르는 셈 가운데 사람 · 스스로 비키기 몫 |
| `items.py`, `waste.py` | 참고 기록(청소 · 틈 · AMCL 오차, 서 있던 시간) |
| `collect.sh` | 판 기록을 저장소로 베낀다 |
| `test_order.py` | 시험. `python -m pytest -q -p no:cacheprovider test_order.py` |

검출 대역은 `tools/vision_stand_in/person_detections.py`다. 로봇마다 하나씩 띄우고 seed를 1 · 2 · 3으로 나눈다.

## `verdict.json`에서 사람 · 비키기 기록 (판정 아님, 시각은 시뮬 초)

| 칸 | 뜻 |
|---|---|
| `person_near` | 로봇마다 사람과 가장 가까웠던 거리 `min_cm`과 때, 닿은 횟수 `touches`(0.5 cm 안). 몸은 x −0.0745 ~ 0.0387 · y ±0.047 m, 사람 반지름 0.04 m |
| `dodges` | 사람 회피 규칙이 직접 몬 구간(`pode_fsm` 로그의 `PERSON_DODGE`): 끼어든 수 `n`, 대응별 수 `modes`, 넘긴 수 `handed`, 몬 시간 합 `drove_s`, 그만둔 까닭 `ended` |
| `yields` | `RECOVERING`이고 `local_yield`가 찬 구간의 수 `n`, 시간 합 `total_s`, 구간마다 (시작, 길이, 단계). 로봇 앞 양보와 정체 복구도 같은 칸을 써서 함께 세어진다 |
| `handovers` | 사람 앞에서 다 기다리고 관제에 넘긴 보고(`BLOCKED` · `person` · `handover`)의 수와 첫 시각, 그 뒤 관제의 첫 사건과 걸린 시간 |
| `node_holds` | 비키며 선 곁의 지점을 쥔 수 `held`. 다른 로봇이 쥔 지점이라 알리기만 한 수는 `only_told` |
| `problems` | 판을 무효로 만드는 까닭: 켠 값이 실제로 뜨지 않음, 사람이나 검출 기록이 판이 끝나기 전에 끊김 |

벽 · 상자 · 로봇끼리 접촉은 앞 판들과 같은 Nav2 발자국으로 잰다.
