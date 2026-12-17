# fleet_1216_fix1

- 주문 SHIPPED 2 / 보고 2
- 10 s 정지 pode2 20:23:19 10 s BLOCKED (1.04, 0.76): **셈**

## 운반 pode1
- **길 바뀐 횟수 0 · 옆 통로로 갈아탄 횟수 0** (plan_kept 27, 목표 2)
- 통로 입구 0.5 s 넘는 멈춤 0번(관제 대기 0번 따로): 없음
- 통로 입구 넘침(지킨 길에서 4 cm 넘게) 2번, 최대 9.5 cm
- 좌우 흔들림(회전 방향 바뀜) 15번
- 길 못 만듦 0번, D44 다시 짜기 없음
- 격리 0

## 청소 pode2
- 바퀴 1 (20:19:52, 234 s): **덮은 비율 0.967**, 건너뛴 줄 2(통째 0) · 남긴 길이 0.48 m, 물건 앞 멈춤 3, Nav2 돌아가기 5(실패 0), 주차 로봇 옆 남김 0
  - 20:20:52 CLEAN_AVOID_AROUND line 8: goes around to (0.785, 0.537), skips (1.163, 0.537)-(0.785, 0.537)
  - 20:21:03 CLEAN_AVOID_AROUND line 9: something is on the way to its start, goes to (1.263, 0.238) by a Nav2 goal
  - 20:21:31 CLEAN_AVOID_AROUND line 12: something is on the way to its start, goes to (1.263, 0.138) by a Nav2 goal
  - 20:22:33 CLEAN_AVOID_AROUND line 11: something is on the way to its start, goes to (1.602, 0.138) by a Nav2 goal
  - 20:22:39 CLEAN_AVOID_AROUND line 8: something is on the way to its start, goes to (1.000, 0.537) by a Nav2 goal
- CLEAN_STUCK 1
- RPP collision ahead 0줄, 1 s로 묶은 정지 0번: 

## 부하 pode1(판 전체)
- 보드 평균 57.9 % · p95 92.2 %, 온도 최대 73.0, 소프트 제한 0 s, 20 Hz 놓침 2번
