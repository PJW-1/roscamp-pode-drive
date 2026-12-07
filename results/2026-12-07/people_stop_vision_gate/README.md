# 비전 종류 게이트(TT-73 사람 멈춤) Gazebo 판 결과 (2026-12-07 저녁)

- 갈래 `feat/people-stop-vision-gate-2026-12-07`(바탕 학원 `a1207/g10` 0079ca5e + B2 갈래). 설계 `DESIGN.md`, 기준 `criteria.md`(판 전 확정 5726ec9f, 숫자 · 규칙은 판 뒤에 바꾸지 않음), 판정 `judge.py`.
- 판 환경: 도메인 61, localhost 한정, 헤드리스, 장면마다 `flock gz.lock` 뒤 precheck rc 0(실물 토픽 없음), 장면당 5판, 상한 10 s.

## 판 1 (18:59 ~ 19:51, 코드 e27dbec4, 원자료 `/home/ane/gz_runs/eve1207/b3/`)

판정: **불합격**(V4 미달). 판 스크립트의 게이트 켬 줄 수 검사도 켬 칸 0으로 틀렸다(아래).

| 칸 · 장면 | 결과 (5판) | 끝 − 기다림 시작 | 최소 거리 · 접촉 | 기준 |
|---|---|---|---|---|
| 끔 `p_long` | ABORTED 5/5, `vision` 칸 없음 | 10.040 ~ 10.060 s | 0.153 ~ 0.163 m, 접촉 0 | V1 채움 |
| 끔 `b_long` | ABORTED 5/5, `vision` 칸 없음 | 10.036 ~ 10.076 s | 0.116 ~ 0.147 m, 접촉 0 | V1 채움 |
| 사람 `p_long` | ABORTED 5/5, `person_in_band`, 게이트 막음 0 | 10.044 ~ 10.116 s | 0.149 ~ 0.161 m, 접촉 0, closer 0, 선 뒤 움직임 0 | V2 채움 |
| 사람 `p_stand` | SUCCEEDED 5/5, 게이트 막음 0 | (재출발) | 0.140 ~ 0.156 m, 접촉 0 | V2 채움 |
| 상자 `b_long` | ABORTED 5/5, `object_in_band`로 게이트가 막음 | **0.024 ~ 0.036 s** | 0.119 ~ 0.149 m, 접촉 0, **선 때 없음** | V3 채움, **V4 미달** |

- V0 채움(모든 칸 유효 5/5), V5 채움(상자 중앙값 0.028 s ≤ 끔 상자 중앙값 10.060 s − 5 s).
- [확정] V4 미달 원인: 게이트가 기다림 첫 주기에 바로 `PatienceExceeded`를 던져, goal이 끝난 순간 로봇은 아직 0.039 ~ 0.046 m/s로 움직이고 있었다(판 끝 0.2 s 동안 ground truth 속도). 그래서 판 구간 안에 `STILL_MPS` 0.01 m/s 아래로 선 때가 없고, `closer_m` · 선 뒤 움직임을 잴 수 없다. 기준은 "선 때를 못 찾으면 실패로 센다". 로그의 "failing the goal while standing"은 상한 경로 문구를 그대로 쓴 것이라 게이트 경로에서는 사실과 달랐다.
- [확정] 게이트 켬 줄 수 0: Nav2 노드는 WARN 수준으로 돌아 플러그인의 INFO 줄("vision kind gate on")이 launch 출력에 나오지 않는다(controller_server의 INFO 줄은 launch 자체 줄 둘뿐). 게이트가 켜졌다는 다른 증거는 있다: 켬 칸 감지 줄에만 `vision` 칸이 있고(끔 칸은 없음, V1), 상자 5판 모두 controller_server WARN "vision kind gate: object_in_band"로 끝났다.
- 같은 실패는 한 번이다(판 1). 그래서 코드를 고쳐 같은 기준으로 판 2를 돈다.

## 고침 (9792b996, 6fc49d0a)

- 게이트가 막아도 controller_server가 넘긴 지금 속도가 `|v| < 0.01 m/s` · `|w| < 0.05 rad/s`(`visionStanding`)가 될 때까지는 기다림(명령 0)만 이어 가고, 선 뒤에 goal을 끝낸다. 서지 않으면 보통 상한(`wait_cap_s`)이 끝낸다.
- 게이트 켬 표시 줄을 INFO → WARN(판 스크립트 검사는 그대로).
- (6fc49d0a, Codex 검토 지적) 막힘 판정 뒤 아직 서지 않은 동안 품은 controller가 예외를 던지면 상한 표지 없이 goal이 끝나던 것: 그동안은 품은 예외를 삼키고 명령 0으로 세운다. 시험 `AnInnerFailureWhileTheGateStopsTheRobotStillEndsAsTheGate`(고치기 전 실패 확인). 재검토 결함 없음.
- 시험: `test_vision_gate` `TheGoalEndsOnlyOnceTheRobotStands`, `test_people_stop` `TheGateHoldsTheRobotUntilItStandsThenFailsTheGoal`. 둘 다 고치기 전(늘 섰다고 보는 stub) 실패를 확인한 뒤 고쳤다. 고친 뒤 `test_vision_gate` 22, `test_people_rule` 37, `test_people_stop` 64, `test_people_wait_capped` 4, `test_wiring.py` 3 모두 통과. `test_people_stop`은 6fc49d0a를 빌드한 직후 첫 전체 실행에서 새 시험 1건이 실패했으나(출력을 남기지 않아 줄은 모름), 이어진 전체 실행 5번(64/64)과 비전 묶음 8번 반복에서 다시 나지 않았다. 시각에 민감한 흔들림일 수 있다[추측].

## 판 2 (코드 6fc49d0a, 원자료 `/home/ane/gz_runs/eve1207/b3_r2/`)

(판이 끝나면 채운다)
