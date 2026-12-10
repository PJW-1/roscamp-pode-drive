| 장면 | 설정 | launch 끝 | 판(유효) | 성공 | 접촉 판 | 10 s 멈춤 | 판정 | 구간 시간 s 평균 | 출발 전 제자리 회전 s 평균 | 실제 길이 m 평균 | 첫 계획 길이 m 평균 | 목표 근처 s 평균 | 근처 제자리 회전 s 평균 | 근처 wz 부호 바뀜 평균 | 끝 방향 오차 ° 평균 | 제자리 회전 누적 ° 평균 · 최대 | 몸 최소 거리 m | 길 유지 kept · changed 합 | rtf 최소 | 다시 보냄 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| O_OUT→O_IN | RPP + NavFn | 예 | 5(5) | 5 | 0 | 0 | 통과 | 5.4 | 0.0 | 0.279 | 0.315 | 4.0 | 2.0 | 0.8 | 4.5 | 105 · 108 | 0.103 | 0 · 0 | 1.00 | 0 |
| O_OUT→O_IN | RPP + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01) | 예 | 5(5) | 5 | 0 | 0 | 통과 | 7.5 | 0.0 | 0.306 | 0.394 | 5.8 | 3.5 | 2.2 | 3.0 | 173 · 299 | 0.103 | 0 · 0 | 1.00 | 0 |
| M_E→Q2 | RPP + NavFn | 예 | 5(5) | 5 | 0 | 0 | 통과 | 7.9 | 0.5 | 0.364 | 0.436 | 4.3 | 2.3 | 2.0 | 4.7 | 147 · 161 | 0.062 | 0 · 0 | 1.00 | 0 |
| M_E→Q2 | RPP + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01) | 예 | 5(5) | 4 | 1 | 2 | 실패 | 14.0 | 0.2 | 0.339 | 0.488 | 6.3 | 3.8 | 4.0 | 36.9 | 164 · 254 | 0.000 | 0 · 0 | 1.00 | 0 |
| O_IN→M_E | RPP + NavFn | 예 | 5(5) | 5 | 0 | 0 | 통과 | 13.0 | 2.2 | 1.129 | 1.205 | 2.0 | 0.1 | 1.6 | 6.0 | 123 · 128 | 0.096 | 0 · 0 | 1.00 | 0 |
| O_IN→M_E | RPP + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01) | 예 | 5(5) | 5 | 0 | 0 | 통과 | 12.9 | 2.3 | 1.123 | 1.167 | 1.7 | 0.0 | 0.2 | 3.3 | 127 · 134 | 0.097 | 0 · 0 | 1.00 | 0 |
| E-3→Q2 옆면 카트 | RPP + NavFn | 예 | 5(5) | 5 | 0 | 0 | 통과 | 12.9 | 2.4 | 1.028 | 1.215 | 1.8 | 0.1 | 1.0 | 3.5 | 142 · 152 | 0.046 | 0 · 0 | 1.00 | 0 |
| E-3→Q2 옆면 카트 | RPP + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01) | 예 | 5(5) | 5 | 0 | 0 | 통과 | 11.8 | 2.0 | 1.007 | 1.058 | 1.7 | 0.0 | 0.6 | 2.1 | 115 · 146 | 0.041 | 0 · 0 | 1.00 | 0 |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 예 | 5(5) | 3 | 0 | 6 | 참고(판정 안 함) | 27.5 | 1.2 | 1.118 | 1.699 | 3.9 | 2.0 | 1.0 | 3.5 | 167 · 243 | 0.019 | 13 · 0 | 1.00 | 0 |

Lattice 갈래 판정: **실패** (NavFn 칸: O_OUT→O_IN 통과, M_E→Q2 통과, O_IN→M_E 통과, E-3→Q2 옆면 카트 통과)

### NavFn 대 Lattice (기록만, 판정 안 함)

| 장면 | 설정 | 판 | 출발 전 제자리 회전 s | 출발까지 s | 구간 시간 s | 도착 근처 wz 부호 바뀜 |
|---|---|---|---|---|---|---|
| O_OUT→O_IN | RPP + NavFn | 5 | 0.0 | 0.2 | 5.4 | 0.8 |
| O_OUT→O_IN | RPP + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01) | 5 | 0.0 | 0.4 | 7.5 | 2.2 |
| M_E→Q2 | RPP + NavFn | 5 | 0.5 | 0.9 | 7.9 | 2.0 |
| M_E→Q2 | RPP + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01) | 5 | 0.2 | 0.5 | 14.0 | 4.0 |
| O_IN→M_E | RPP + NavFn | 5 | 2.2 | 2.6 | 13.0 | 1.6 |
| O_IN→M_E | RPP + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01) | 5 | 2.3 | 2.7 | 12.9 | 0.2 |
| E-3→Q2 옆면 카트 | RPP + NavFn | 5 | 2.4 | 2.8 | 12.9 | 1.0 |
| E-3→Q2 옆면 카트 | RPP + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01) | 5 | 2.0 | 2.4 | 11.8 | 0.6 |

### 길 유지 판단 줄 (기록만)

| 장면 | 설정 | 판 | 판 시작 뒤 s | 줄 |
|---|---|---|---|---|
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 0 | 7.4 | kept the route: new plan 1.61 m by another way, kept 1.40 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 0 | 8.4 | kept the route: new plan 1.16 m by another way, kept 1.25 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 0 | 9.5 | kept the route: new plan 1.03 m by another way, kept 1.12 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 2 | 6.3 | kept the route: new plan 1.44 m by another way, kept 1.54 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 2 | 8.4 | kept the route: new plan 1.16 m by another way, kept 1.25 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 2 | 9.4 | kept the route: new plan 1.03 m by another way, kept 1.13 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 2 | 10.5 | kept the route: new plan 0.94 m by another way, kept 1.00 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 4 | 5.3 | kept the route: new plan 1.55 m by another way, kept 1.65 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 4 | 7.4 | kept the route: new plan 1.31 m by another way, kept 1.40 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 4 | 8.4 | kept the route: new plan 1.18 m by another way, kept 1.26 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 4 | 9.5 | kept the route: new plan 1.06 m by another way, kept 1.15 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 4 | 10.5 | kept the route: new plan 0.95 m by another way, kept 1.03 m |
| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 4 | 11.6 | kept the route: new plan 0.97 m by another way, kept 0.89 m |
그림: /home/ane/gz_runs/lattice_gz4_2026-12-10/plots/oo_oi.png
그림: /home/ane/gz_runs/lattice_gz4_2026-12-10/plots/me_q2.png
그림: /home/ane/gz_runs/lattice_gz4_2026-12-10/plots/oi_me.png
그림: /home/ane/gz_runs/lattice_gz4_2026-12-10/plots/e3q2_cart_side.png
그림: /home/ane/gz_runs/lattice_gz4_2026-12-10/plots/e3q2_cart_aisle.png
