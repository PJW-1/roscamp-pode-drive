# ZoneWorld 시험 고침을 main에 넣음 (2026-12-12 밤, 사용자 21:40 지시 C · D)

## 무엇

- 바탕: 개인 main `64a17e711`(12-12 저녁 팀 dev 동기화 병합).
- 넣은 것: 팀 PR 브랜치 `fix/zoneworld-dock-front-2026-12-11`의 시험 · 시뮬 세계 커밋 10개를 `cherry-pick -x`로 차례대로 얹었다(브랜치 `fix/zoneworld-tests-main-2026-12-12`, 끝 `c30ae0094`). 원 커밋은 `65952e1ce` · `eb5d3a03d` · `87b801763` · `626f98668` · `7170799f7` · `ebb2303f5` · `5494c58ff` · `1eb7aa535` · `b76b91149` · `b49640087`이다. 각 커밋 메시지 끝 `(cherry picked from …)` 줄이 원 SHA다.
- 뺀 것: 같은 브랜치의 `9e7a8cc09`(주차 y 0.103, 실물 파일). 사용자 지시대로 실물 코드 커밋은 넣지 않았다.
- 바뀐 파일: `sim/fake_robots`(ZoneWorld `world/apply.py`, `dock_front.py`, `fake_pode_node.py`, 헤드리스 판정 `runs.py` · `invariants.py`와 그 시험)와 `pode/pode_fsm/test/test_ros_no_motion.py`뿐이다. 실물 로봇 · 관제 코드는 바뀌지 않는다.
- 까닭: main `64a17e711`에서 시험 5건이 실패했다(release 회귀 R2에서 확인, 키트 README 10.1절 1번).
  - `fake_robots` `test_world_cleaner` 4건(개인 전용 시험): 헤드리스 세계 ZoneWorld가 팀 #61의 `dock_front` 앞 자리(W_F · O_F) 도킹을 흉내 내지 못한다. 12-11 동기화 병합 기록(`docs/merge_team_dev_sync_2026-12-11.md`) 2.2절 10 ~ 13번 · 2.5절 2번.
  - `pode_fsm` `test_ros_no_motion::test_zone_goals_give_the_same_sequences_as_fake_pode` 1건: 팀 #61 회귀로, 팀 dev에서도 실패한다(무동작 pode_fsm은 자리와 상관없이 Dock 성공, 가짜 Pode는 앞 자리 밖이면 실패). 같은 기록 2.5절 1번. 넣은 커밋 가운데 `55f91dda3`(원 `87b801763`)이 시험을 도크 앞 자리에서 Dock을 보내게 바꾼다.
  - 같은 기록 2.2절 14번(`test_world_local_yield`)은 원인이 달랐고, 12-11 병합 때 `57248909`(시험 장면을 옮김)로 이미 main에 들어가 이번 5건에 들지 않는다.
  - 12-12 저녁 main 병합의 조건(사용자 15:00, H4 관문)에는 전체 시험이 없었고, 그 병합 때 이 5건은 실패로 남았다.

## 시험 (판 전 기준: 바뀐 세 패키지의 시험이 실패 0)

깨끗한 WSL 사본(`git clone --shared` + `checkout --detach c30ae0094`)에서 `colcon build` 뒤 패키지별 `pytest`를 돌렸다. 스크립트 `zw_main.sh`, 요약 `zw_main.out`, 끝 줄 `tail_*.txt`.

| 패키지 | 결과 |
|---|---|
| 빌드 | 24 패키지 성공 |
| `sim/fake_robots` | 1352 passed, 1 skipped, 30 xfailed (실패 0) |
| `pode/pode_fsm` | 748 passed, 6 skipped (실패 0) |
| `sim/fleet_gz_sim` | 699 passed (실패 0) |

- 첫 판은 사용자 "잠깐 스톱"(21:55)으로 시험 중간에 껐고(빌드는 통과), 22:37 재개 뒤 처음부터 다시 돌린 결과가 위 표다.
- 전체 시험(12-11 G2 범위)은 다시 돌지 않았다. 이 병합에서 본 것은 바뀐 세 패키지뿐이다.
- Codex 검토(cherry-pick 범위, 1회): 결함 없음.

## 같은 커밋을 ②(release/demo-1214b)에도

같은 10개를 `0cb3a0378` 위에 얹어 `d71384f17`을 만들고 push했다. main 쪽과 diff가 같다. 회귀 R2의 다른 시험 실패 둘(원호 기준 파일 1건, 시험 launch 2건)은 창 1 `e21041ecb` · `959a88d48`로 이미 `0cb3a0378`에 들어 있다. main에는 그 원인 커밋(`95590d6e8`, `79b1141d1`)이 없어서 넣을 것이 없다(`coverage_plan_before_corner_arc.json` 없음, main의 `real_pode.launch.py` `_fsm()`은 `plan_keep`을 읽지 않음).
