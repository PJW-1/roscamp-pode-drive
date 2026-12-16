# 12-14 실제 마커 도킹 주문 판 2회차 판정 기준 (TAG `1214_s6_dock3`, 판 전에 커밋)

1회차(`1214_s6_dock2`, `results/2026-12-14/real_s6_dock/README.md`)에서 본 문제를 고친 판이다. 사용자 지시(12-14 17:2x): 청소 로봇도 주차할 수 있게 고치고 실물로 시험한다.
ID 3 다가가기 거리는 사용자가 "그렇게 하던지"로 정했다.

- 시험 단계: 실물(카메라 · 마커 · 실제 바닥이 있어야 확인된다. 관제 쪽은 헤드리스 시험으로 먼저 확인함)
- PC: 팀 저장소 로컬 브랜치 `test/dock-real-2026-12-14` f2edff3cb 빌드본 `~/gg_build/dock-test-1214`
  - dee75d3b0 · df70c71f3: 청소 로봇 집 칸(P-1) 마커 도킹 스위치 `clean_home_dock`(키트 `CLEAN_DOCK=true`).
    E-1에서 남쪽 마커를 보고 서서 Dock P-1. 결과 뒤 새 보고로 칸 안(E-1 ~ P-1 거리의 절반 0.068 m 이내)에 섰는지 본다.
    실패하면 E-1로 돌아가 다시, 두 번 실패하면 그 바퀴는 후진 다리. 청소 도킹도 운반 도킹과 같은 멈춤 시계(`dock_stall_s` 130 s)
  - 79f79e86d · f2edff3cb: 도킹 노드 `dock_markers` 짝(`WORK:1 OUTBOUND:3 P-1:2 P-2:2 P-3:2`)과 ID 3 `approach_forward_front_m` 0.10 → 0.13
  - 헤드리스: 새 시험 15개 통과, `test_zone_dock_front` · `test_zone_cleaning` 통과, 키트 `test_fleet.sh` 실패 0
- 로봇: C(`8e95427a`) 그대로, `DOCK_STUB=1`. 프로필 `demo_1214.conf` 위에 `DOCK_FRONT=true DOCK_MODE=node ALLOW_DOCK_NODE=1 NAV_CTL=rpp CLEAN_DOCK=true`
- 도킹 노드 · camera_rx 세 대 모두, PC 망 설정은 1회차와 같음(SHM 16 MB). PC bag은 슈퍼 클라이언트로 고침(1회차 0개)
- 마커는 그대로(5 cm, 도킹 노드 코드의 `MARKER_LENGTH` 0.05와 같아야 함)

## 판정 (모두 맞아야 합격)

| 항목 | 기준 | 재는 법 |
|---|---|---|
| 출고 | 주문 4건 출고, 출고 처리 때 로봇이 O에 있음 | 관제 결과 · jsonl, 출고 때 로봇 위치 |
| 도킹 W(ID 1) · O(ID 3) · P-2 · P-3(ID 2) | 도킹 노드가 받은 Dock마다 결과를 적고, 결국 그 도크에 들어감. 다른 칸 · 다른 마커로 들어가면 불합격 | 도킹 노드 로그, PC bag `dock/_action/*`, 로봇 bag |
| 주차 P-1(청소) | 도킹 노드가 Dock P-1을 받아 성공하고 관제가 칸 안 도착으로 받음(`CLEAN_LAP_DONE ... at P-1`). 후진 다리로 대신 들어가면(`CLEAN_HOME_DOCK_FALLBACK`) 불합격 | 도킹 노드 로그, 관제 사건 |
| 격리 | 0 | 관제 기록 |
| 접촉 | 0 | 사람 눈, 휴대폰 영상 |
| 끝 상태 | 세 대 IDLE | `/<ns>/state` |
| 끝 자리 | 사용자 테이프(기록, 합격 기준 없음) | 사용자 |

- 재시도 · 실패 사유 · 걸린 시간은 도킹마다 적는다(합격 기준 아님). 1회차처럼 다른 칸으로 가는 로봇이 보이면 바로 멈춘다(그때까지 기록, 불합격)
- 판 전에 알고 있는 것: 정면 도킹 실패 뒤 관제는 앞 자리에서 그대로 다시 부른다(팀 README I-5, 바꾸지 않음). pode1 W 찾기 약 21 s(원인 모름)
