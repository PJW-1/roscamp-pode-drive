# D14 남쪽 통로 CLEAN_STUCK: 예측 모드(clean_conflict: predict)

가지 `feat/clean-predict-2026-12-17`, 바탕 `54a1e8693`(`feat/clean-avoid-fix2-2026-12-17` + `origin/main`). 스위치는 관제 값 `clean_conflict`(기본 `hold`)다.

## 옮기며 바꾼 것

`origin/feat/clean-predict-1214`의 커밋 셋을 옮겼다. 그 뒤에 들어온 기능과 맞물리는 두 곳만 더 고쳤다.

- 물체를 돌아가야 하는 줄(`clean_nav2_avoid` · `clean_avoid_remember`)은 예측 모드의 줄 고르기가 건너뛰고, 맨 앞에 왔을 때 전처럼 보낸다.
- 주차해 서 있는 운반 로봇은 "곧 지날 띠"(0.20 m)가 아니라 지금 자리(0.18 m, hold와 같음)로만 본다. 안 고치면 주차 로봇에 걸리는 줄 끝을 남기는 기능과 거리가 어긋나, 청소 로봇이 몇 mm씩 가다 서기를 되풀이했다(개발 seed 1).

## 판 전 기준 (결과를 본 뒤 바꾸지 않는다)

왜 이 단계인가: 관제의 줄 고르기 · 비키기 판단만 바뀌므로 헤드리스로 본다(`docs/시험_단계_안내.md`).

- 장면: v7 지도, 운반 pode1(P-2) · pode2(P-3), 청소 pode3(P-1), 주문 12건을 처음부터 올린다. 청소 로봇은 바퀴마다 **남쪽 통로 줄 9 ~ 13만** 닦고 세 바퀴를 돈다. 주문과 세 바퀴가 모두 끝나면 판을 끝낸다(상한 1800 s, 90 s 동안 사건이 없으면 멈춤).
- 설정: 실물 데모의 청소 스위치와 같되 `clean_route_legs`만 끈다. 켜면 hold에서도 이 장면의 `CLEAN_STUCK`이 0이라(개발 seed 1 ~ 6, 주문 6건 · 12건) 줄었는지 볼 수 없다. 끄면 개발 seed 1 ~ 8에서 18번 난다.
- seed 211 ~ 215(처음 씀), hold · predict 5판씩, 로봇마다 난수를 나눈다.
- 명령: `python3 results/2026-12-17/clean_small/d14/run_south.py --set clean_route_legs=false --out round1`

합격(모두):

1. `CLEAN_STUCK` 합이 predict에서 hold보다 적다.
2. 주문을 못 끝낸 판이 늘지 않는다(차이가 2√합 안).
3. 새 위반 0: 같은 seed의 hold 판에 없던 종류의 위반이 predict 판에 없다.
4. 판이 끝난 시각(주문과 청소가 모두 끝난 때)의 평균이 hold의 +20 % 안이다.

기록만: 같은 seed로 `clean_route_legs`를 켠 실물 데모 설정 5판씩(`--out demo`), 최소 거리, 비키기 · 미룸 · 포기한 줄 수.

멈춤: 같은 실패가 두 번이면 그 칸을 멈추고 기록한다. 미달이면 값을 바꿔 다시 재지 않는다.

미리 아는 것: 개발 seed 1 ~ 3에서 `CLEAN_STUCK`은 6 → 8이었고, seed 3에서 위반 `I8_NODE`(쥐지 않은 지점에 섬)가 2번 났다. 예측 모드는 남이 쥔 지점을 쥐지 않고 지나가게 만든 것이라, 그 지점 위에서 멈추면 이 위반이 난다.
