# 좁은 틈 costmap 회귀 판 요약 (/home/pjw/gz_runs/ngc1211)

| 장면 | 판 | 판정 | 값 | 기존 값(비교용) |
|---|---|---|---|---|
| 운반 왕복 G4 | run1 | PASS | 출고 8/8, 224.4 s, RTF 0.972, min_gap 0.229 m, near 0 |  |
| 운반 왕복 G4 | run2 | PASS | 출고 8/8, 226.6 s, RTF 0.988, min_gap 0.176 m, near 0 |  |
| 운반 왕복 G4 | run3 | PASS | 출고 8/8, 223.4 s, RTF 0.990, min_gap 0.223 m, near 0 |  |
| 운반 왕복 G4 | **종합** | **PASS** | PASS 3 / 3판, 시간 평균 224.8 s | 12-10 1판 PASS(8/8, 222.2 s, RTF 1.0, min_gap 0.207 m; results/2026-12-10/team_dev_sync/g4/verdict.txt), 12-08 224.6 s |
| H4 장면 | 1_on | RTF 0.992 | 출고 8, STUCK 0, 만남 아니오, Q2 뒤 틈 0.215 m(엇갈림 0), 청소 O_IN 88.0 s, 벽 · 진열대 0.024 m, 기록 끝 307.7 s; G4 항목: IDLE True, pode_fsm 죽음 0 True, 접촉 0 True(near 0, min_gap 0.208 m) |  |
| H4 장면 | 2_on | RTF 0.994 | 출고 8, STUCK 0, 만남 아니오, Q2 뒤 틈 0.114 m(엇갈림 0), 청소 O_IN 82.6 s, 벽 · 진열대 0.023 m, 기록 끝 304.1 s; G4 항목: IDLE True, pode_fsm 죽음 0 True, 접촉 0 True(near 0, min_gap 0.198 m) |  |
| H4 장면 | 3_on | RTF 0.989 | 출고 8, STUCK 0, 만남 아니오, Q2 뒤 틈 - m(엇갈림 None), 청소 O_IN 22.1 s, 벽 · 진열대 0.002 m, 기록 끝 310.6 s; G4 항목: IDLE True, pode_fsm 죽음 0 False, 접촉 0 None(near None, min_gap - m) |  |
| H4 장면 | **종합** | **fail** | 만남 0/3판, 청소 O_IN 합 192.7 s; 합격 아닌 항목: pode_fsm_deaths_0=False | 12-02 켬 끝까지 3판(2 · 4 · 6_on; results/2026-12-02/cleaner_h4/remeasure/gz/table_h4.md): 출고 8 · 8 · 8, STUCK 0, 만남 0/3, Q2 뒤 35 s 틈 0.198 · 0.110 · 0.142 m(엇갈림 0), 청소 O_IN 88.2 + 83.3 + 86.8 = 258.3 s, 벽 · 진열대 0.024 · 0.020 · 0.024 m, 기록 끝 332 · 306 · 301 s |
| 청소 한 바퀴(lap main) | lap_main_1 | pass | 참 덮음 0.8927, 바퀴 119.9 s, RTF 0.993, 거짓 BLOCKED 0, STUCK 0, ERROR 0 |  |
| 청소 한 바퀴(lap main) | lap_main_2 | pass | 참 덮음 0.8955, 바퀴 120.2 s, RTF 0.996, 거짓 BLOCKED 0, STUCK 0, ERROR 0 |  |
| 청소 한 바퀴(lap main) | lap_main_3 | pass | 참 덮음 0.8983, 바퀴 - s, RTF 0.995, 거짓 BLOCKED 0, STUCK 0, ERROR 0 |  |
| 청소 한 바퀴(lap main) | **종합** | **pass** | pass 3 / 3판, 참 덮음 평균 0.8955 | 12-10 lap_main 3판 모두 pass, 참 덮음 평균 0.8960(lap_off 0.8941; origin/feat/rotate-safe-2026-12-10 results/2026-12-10/rotate_safe_gz/runs1/analysis_lap_*.jsonl) |
| 옆면 카트 RPP + NavFn | 판 0 | 유효 | SUCCEEDED, 접촉 0, 10 s 멈춤 0, 구간 13.1 s, 몸 최소 0.059 m, RTF 0.995 |  |
| 옆면 카트 RPP + NavFn | 판 1 | 유효 | SUCCEEDED, 접촉 0, 10 s 멈춤 0, 구간 13.3 s, 몸 최소 0.063 m, RTF 0.998 |  |
| 옆면 카트 RPP + NavFn | 판 2 | 유효 | SUCCEEDED, 접촉 0, 10 s 멈춤 0, 구간 13.3 s, 몸 최소 0.068 m, RTF 0.991 |  |
| 옆면 카트 RPP + NavFn | **종합** | **통과** | 판 3(유효 3) / 3, launch 끝 예, 성공 3, 몸 최소 0.059 m, 구간 평균 13.2 s | lattice_gz4 e3q2_cart_side RPP + NavFn(2.5 cm) 5판: 성공 5, 몸 최소 4.6 cm, 구간 12.9 s (origin/feat/lattice-hall-2026-12-09 results/2026-12-10/lattice_gz4/summary.md) |
