# 12-14 실물 8단계: 통합 판(MPPI + 청소 고침 + 실제 마커 도킹, 3대) — 판 전 기준

판 기준은 판 전에 커밋하고, 결과를 본 뒤 바꾸지 않는다.

## 판 구성

- 로봇: 세 대 모두 C(8e95427a) 그대로 + `DOCK_STUB=1`(로봇 쪽 Dock 서버는 `/podeN/dock_fsm`으로 비켜남). 배포 없음, 로봇에 설치 없음.
  청소 로봇 pode2(P-1), 운반 pode1(P-2) · pode3(P-3), 모두 북쪽을 보고 시작.
- PC 관제: 마커 도킹 2회차 빌드(`~/gg_build/dock-test-1214`, 팀 로컬 test/dock-real-2026-12-14 f2edff3cb)에
  fleet_core만 덧씌움(`~/real_1214/step8/install_it`) = 이 브랜치 test/integrated-1214 **cc2f23fdd**.
  - 개인 main b73b671c + feat/clean-wait-holder-2026-12-14(충돌 없음)
  - 팀 관제 쪽 고침: da3a25ff8(출고 ID 3 정면) · dee75d3b0(clean_home_dock) · df70c71f3(Codex 고침) · f2edff3cb(시험 기대값)
  - 합칠 때 고친 것(헤드리스에서 찾음, 시험 먼저):
    - 4c40750fe: `clean_route_legs`로 집에 올 때 `clean_home_dock`이면 E-1에서 마커 쪽을 보고 선다(전엔 북쪽을 보고 서서 Dock P-1 두 번 실패 → 후진, seed 1~3).
    - d6f95cc2c: 바퀴를 막 시작해 입구 둘레에서 집으로 돌아갈 때 입구에 바로 서서 마커를 본 뒤 Dock을 부른다(seed 2 · 4, I4_COMMAND).
      팀 markers.py의 front 거리는 ID 3 도크가 있을 때만 요구한다(예전 지도 재생 시험이 깨졌다).
    - cc2f23fdd: 바로 서기 표시는 goal을 보냈을 때만 남긴다(Codex).
  - 지도: `out_out` 꺾는 점 x 0.20 · `O_OUT` (0.20, 0.64) · 팀의 `front_out_o`도 x 0.20으로 맞춤(팀은 0.18). 출고 O = ID 3 서쪽 벽 정면,
    dock.yaml `dock_markers` 짝 `WORK:1 OUTBOUND:3 P-1:2 P-2:2 P-3:2`(판 전 확인 `~/real_1214/step8/map_check.txt` 모두 OK).
- 설정: `demo_1214.conf` + `NAV_CTL=a3g BAG_COSTMAP=0 DOCK_FRONT=true DOCK_MODE=node ALLOW_DOCK_NODE=1 CLEAN_DOCK=true CLEAN_MAX_LAPS=2`.
  관제 params: 키트 값에 `clean_route_legs: true`, `clean_skip_parked: true`(②), `clean_wait_near_m: 0`(① 끔).
- 도킹 노드 · camera_rx는 PC에서 세 대, SHM 16 MB 프로필(`~/real_1214/step6/shm16.xml`), PC bag은 슈퍼 클라이언트.
- 장애물 1개: 5단계 자리(청소 줄 위, 사용자가 놓음).

### ① 끔: 헤드리스 판 두 번 미달

- 두 번째 판(seed 16~25, 같은 난수): 기준 5 주문 지연 미달. 원인 분석은 feat/clean-wait-holder-2026-12-14 README.
- 세 번째 판(seed 36~55, 로봇마다 난수 `--rng-per-robot`, 기준 3a533890e): 기준 6 덮은 비율 0.958 → 0.929(−0.029, 한도 0.02) 미달.
- 같은 항목이 두 번 미달이라 ①은 멈추고 기록한다. 이 판에서는 끈다.

### ②가 일할 상황: 키트 방법만

키트에는 청소 시작을 늦추는 스위치가 없다. 새 코드는 쓰지 않고 키트의 `CLEAN_MAX_LAPS=2`로 두 바퀴를 돌려,
운반 로봇이 주차한 뒤에도 청소 줄(둘째 바퀴)이 남게 한다. 헤드리스(같은 설정, seed 1~8)에서 ②는 판마다 2~4번 일했고
(둘째 바퀴 P-3 앞 줄 12 · 13), 집 도킹 실패 0 · 후진 0 · STUCK 0 · 위반 0이었다(`~/real_1214/step8/headless_full.txt`).
실물에서 운반 로봇이 주차한 때 청소 로봇이 둘째 바퀴에 있을지는 보장하지 못한다. 일하지 않으면 "② 일하지 않음"으로 적는다.

### 처음 쓰는 조합

- O 출발 x 0.20 + 새 O(ID 3 정면, 0.213)는 실물에서 처음이다. O 출발 벽 틈 · 넘침은 기록만 한다.
- 경로 다리 + 집 칸 마커 도킹 + 위 고침 세 개는 실물에서 처음이다.

## 판 전 확인(움직임 없음, `~/real_1214/step8/pre8.sh`)

- 세 대 카메라 hz 약 17(15~19 밖이면 멈춤).
- `/podeN/dock` 서버: 관제 전 로봇 쪽은 `/podeN/dock_fsm`만 있다. PC dock_server를 관제와 같은 dock.launch.py · dock.yaml로 단독으로
  띄워 로봇마다 서버 수 1을 확인하고 내린다. 관제를 켠 뒤 서버 수는 기록으로 다시 적는다.
- 세 대 경로 보고(`/podeN/move_plan` 발행자 ≥ 1), 상태.
- 로봇 온도 · get_throttled · 배터리(기록만, 배터리로 막지 않는다).

## 합격 기준(모두 만족해야 합격)

1. 주문 4건 출고(출고 때 O에 있음).
2. Dock마다 그 도크로 들어감(다른 칸 · 다른 마커 0).
3. 격리 0.
4. 접촉 0(사용자 눈).
5. 청소 로봇이 P-1에 마커 도킹으로 귀환하고 `CLEAN_STUCK` 0.
6. 끝에 세 대 IDLE.

## 기록만

- 도킹별 시간 · 재시도 · 실패 사유.
- MPPI 20 Hz 놓침(7단계 27 · 20번과 나란히) · A3g 계산 시간.
- 로봇 CPU · 온도.
- ① · ② 사건 수와 청소 로봇이 남 때문에 선 시간(①은 꺼서 0이어야 한다).
- O 출발 벽 틈 · 넘침.
- `clean_avoid` 사건.
- 집 칸 바로 서기(경로 다리 고침)가 일한 수, 집 칸 도킹 실패 · 후진 수.

## 정지 규칙

- 접촉이나 다른 칸 진입이면 바로 정지한다.
- 그 밖의 실패는 끝까지 돌려 기록한다.
- 같은 실패 두 번이면 그 항목은 멈추고 기록한다. 안전 검사는 풀지 않는다.

## 기록할 것

로봇 bag(영상 원본 뺌), PC bag, 관제 · 도킹 노드 로그, CPU 로그, 휴대폰 영상(사용자).
