# D3 보기 판 기록 표 (판정 아님)

`python3 results/2026-12-13/lattice_gz/scripts/d3_table.py --root ~/gz_runs/lattice_gz_2026-12-13/d3/sim` 출력(12-14 01:5x, WSL).
화면 켬(`gui:=true rviz:=true`), 칸마다 2판, A3g + Lattice(GoalRelax 안 SmacPlannerLattice).

## tb_pre__lattice

| 장면 | 설정 | 판 | 출처 | 결과 | 시간 s | 가던 중 회전 | 회전 시간 s | 0.5 s 멈춤 | 5 mm 사건 | 접촉 | 10 s 멈춤 | 몸 최소 m | 카트 m | 모서리 m | collision ahead | 10~15 cm 속도 | 실시간 비 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tb_pre | lattice | 0 | tb_pre__lattice | SUCCEEDED | 15.82 | 0 | 3.36 | 0 | 0 | False | 0 | 0.015 | 0.015 | 0.050 | 0 | 0.120 (34) | 1.000 |
| tb_pre | lattice | 1 | tb_pre__lattice | SUCCEEDED | 13.66 | 0 | 2.94 | 0 | 0 | False | 0 | 0.029 | 0.044 | 0.033 | 0 | 0.120 (64) | 1.000 |

상태 done, 유효 2판, 성공 2, 접촉 0판, 카트 0.015 m, 10 s 멈춤 0, 가던 중 회전 0, 평균 시간 14.74 s

## e3q2_cart_aisle__lattice

| 장면 | 설정 | 판 | 출처 | 결과 | 시간 s | 가던 중 회전 | 회전 시간 s | 0.5 s 멈춤 | 5 mm 사건 | 접촉 | 10 s 멈춤 | 몸 최소 m | 카트 m | 모서리 m | collision ahead | 10~15 cm 속도 | 실시간 비 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | lattice | 0 | e3q2_cart_aisle__lattice | SUCCEEDED | 15.63 | 0 | 2.91 | 1 | 0 | False | 0 | 0.024 | 0.035 | 0.037 | 0 | 0.093 (68) | 1.000 |
| e3q2_cart_aisle | lattice | 1 | e3q2_cart_aisle__lattice | SUCCEEDED | 11.94 | 0 | 1.90 | 0 | 0 | False | 0 | 0.009 | 0.009 | 0.052 | 0 | 0.087 (59) | 1.000 |

상태 done, 유효 2판, 성공 2, 접촉 0판, 카트 0.009 m, 10 s 멈춤 0, 가던 중 회전 0, 평균 시간 13.79 s
