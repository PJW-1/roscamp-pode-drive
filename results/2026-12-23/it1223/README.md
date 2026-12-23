# 2026-12-23 낮 팀 통합 시험 기록과 그 뒤의 분석

로봇 셋(운반 pode1 · pode3, 청소 pode2)의 bag과 로그, 우리 관제 기록, 도킹 각도 분석을 모았다. 저녁 실물 판(`1223_*`)은 `data/real-1217-3robot`과 `docs/real-checklist-2026-12-23` 가지에, `pode_fsm` 교착 재현과 감시 시험은 `exp/fastdds-6502-2026-12-23` 가지에 있다.

## 무엇이 있나

| 폴더 | 내용 |
|---|---|
| `robot/<로봇>/it_1223_1 ~ 3` | 10:50 ~ 15:00에 로봇에서 녹화한 bag. 이 시간의 관제 기록은 이 PC에 없다 |
| `robot/<로봇>/it1223_1` | 15:17 ~ 16:28 판의 bag |
| `robot/<로봇>/logs` · `roslog.tar.zst` | 띄우기 로그, 프로세스별 CPU(1 s마다), 노드 로그 |
| `fleet/` | 우리 관제의 입력 · 명령 기록 두 판(`fleet_it1223_1` 15:20 ~ 15:36, `_2` 15:36 ~ 16:27), 설정, 도킹 진단 표 |
| `wall_angle/` | 출고대에서 옆벽과 앞벽 각도가 다른 까닭(`result.md`) |
| `park_angle/` | 주차 끝 각도 비교(`result.md`) |
| `team_branches/` | 팀 저장소에 아직 올리지 않은 로컬 가지 넷 |
| `tools/` | 이날 쓴 시작 · 감시 · 분석 스크립트 |

푸는 법: `robot/`에서 `find . -name "*.mcap.zst" -exec zstd -d {} +`. 원본과 같은지는 **모두 푼 뒤** 같은 폴더에서 `sha256sum -c sha256_it_1223.txt`(오전 · 14시대), `sha256sum -c sha256_it1223_1.txt`(오후). 로봇과 PC의 시계 차이는 `robot/clock.json`(저녁에 잼). `it_1223_*`의 마지막 조각 7개는 끝이 닫히지 않은 채 남아 있어 그대로는 열리지 않을 수 있다(`mcap recover`).

## 15:20 ~ 16:27 판에서 있었던 일 (관제 기록)

| 때 | 일 |
|---|---|
| 15:25 · 15:33 | 주문 0009 · 0010 출고 처리(SHIPPED) 뒤 출고 팔 `ARM_FAULT`, 교체가 `NOT_READY`로 실패. 두 번째는 60 s 시간 초과 뒤 |
| 15:36 | 교체 기다림을 120 s로 늘려 관제만 다시 띄움 |
| 15:40 ~ 15:44 | 주문 0011이 `UNKNOWN_TARGET`으로 멈췄다가 취소(팔 쪽 품목 표에 `choco_ball`이 없음) |
| 15:47:46 | pode3의 `pode_fsm`이 WORK에서 멈춤. 15:51에 pode3을 다시 띄움 |
| 15:54 · 16:00 | 주문 0012 · 0013 출고(SHIPPED) |
| 16:00:59 | E-3에서 `NAV_ABORTED`, 도킹 `NOT_FACING_MARKER`로 한 번 다시 함 |

- 멈춤은 Fast DDS의 알려진 교착(#6502)과 증상이 가장 잘 맞는다. 로봇에서 스레드를 떠 보지는 않았다.
- 이 PC와 로봇의 소켓 버퍼를 8 MB로 늘렸다. 다시 켜면 되돌아간다.

## 도킹 각도

- 출고대에서 틀린 것은 옆벽 값이다. 라이다가 10 cm 안쪽 거리를 길게 읽고, 몸이 벽 뒤쪽을 가린다. 벽 정렬을 켠 pode1은 약 2.3도, 끈 때는 1도 안팎 틀어졌다.
- 도킹은 팀의 마커 방식을 그대로 쓰고 라이다를 더하지 않는다. `wall_align`은 끈다.

## 팀 저장소에 올리지 않은 가지

`team_branches/local_branches_1223.bundle`에 커밋 그대로 들어 있다. 팀 저장소에서 `git fetch <bundle 경로> 'refs/heads/feat/*:refs/heads/restore/*'`로 꺼낸다. `.diff`는 읽기용이다.

| 가지 | 끝 커밋 | 내용 | 기본 |
|---|---|---|---|
| `feat/fsm-hang-watch` | 7f4a993fb | `pode_fsm` 교착 감시와 자동 복구 | 끔 |
| `feat/clean-order-delay` | 93531ff81 | 첫 주문 뒤 청소 시작을 늦추는 값 `clean_order_delay_s` | 0 s |
| `feat/dock-wall-align` | 5537789cc | 측면 도킹을 라이다 벽에 맞추기. **쓰지 않기로 함** | 끔 |
| `feat/dock-park-angle` | 5a4a1a05a | 위 + 주차 180도 목표 고치기 `park_turn_fix`. **쓰지 않기로 함** | 끔 |
