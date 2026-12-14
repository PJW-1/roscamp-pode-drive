# 4단계: 청소 로봇 혼자 한 바퀴 + 줄 위 물건, `1214_s4_ca2`

- 절차: `cleaner_1214b.md` 6.1 ~ 6.3절(판 2), 판 기준 6.5절(`docs/monday-readme-1214` 2c69a3e1, 판 전 커밋). 오늘 PC 트리 `c-1214-pc`(39ef22a2)로 옮긴 스크립트 `prep4.sh` · `fleet4.sh`, 집계 `ev.py`(문서 0.2절 `ev` 그대로).
- 코드: 로봇 C `8e95427a`, 관제는 지금 코드(스위치 없음). params는 SRC에서 `clean_max_laps 1` · `clean_edge_every 0` · `clean_edge_corner_radius_m 0` · `clean_avoid true`만 바꿈(띠 기본 0.185 m).
- 청소 pode2만 띄움(P-1, 시작 자리 score 1.00, 배터리 87.4 %, 61.8 °C, 전역 비용 지도 받음). pode1 · pode3는 스택을 내린 채 P-2 · P-3에 섬.

## 문서와 다르게 한 것

- 물건: 줄 6 (1.413, 0.638)의 12 × 10 cm 상자 대신 **2단계부터 있던 장애물 그대로**(사용자: "장애물이 어디 있든 작동해야 된다"). 걸린 것은 (1.35, 0.09) 근처 장애물로, 줄 9 · 11 · 12에 걸린다.
- 바퀴 끝 다시 시도 전에 물건을 치우지 않았다. 그래서 다시 시도가 또 막혀 `CLEAN_SKIPPED`로 끝났다(문서: 물건이 그대로 있으면 정상).
- 판 1(물건 없음)은 하지 않았다.

## 결과(13:29:03 관제 시작, 바퀴 134.2 s)

| 관제 뒤 s | 사건 |
|---|---|
| 70.2 | 줄 9: 치명 칸 (1.325, 0.155) 앞 (1.154, 0.299)에서 멈춤 → (1.475, 0.238)로 돌아감 |
| 75.5 | 줄 9: 돌아가다 (1.385, 0.185) 앞 (1.434, 0.248)에서 멈춤 → (1.525, 0.238)로 돌아감 |
| 88.6 | 줄 11: (1.385, 0.135) 앞 (1.674, 0.182)에서 멈춤 → 너머 빈자리 없음, 0.39 m 건너뜀(`CLEAN_AVOID_GAP`) |
| 89.0 | 줄 12: (1.385, 0.135) 앞 (1.669, 0.170)에서 멈춤 → (1.188, 0.138)로 돌아감 |
| 109.9 | 줄 11 다시 시도(`CLEAN_AVOID_RETRY`) |
| 110.1 | 다시 시도도 (1.345, 0.135) 앞 (1.226, 0.237)에서 멈춤 → `CLEAN_SKIPPED` |
| 134.2 | `CLEAN_LAP_DONE lap 1 in 134.2 s: 14/15 lines, 0 deferrals, skipped [], 0 gaps, covered 0.926 of the clean grid, at P-1`, `CLEAN_LAPS_END 1 laps done, stays at P-1` |

- 사건 수(`ev_1214_s4_ca2.txt`): AVOID_STOP 5, AROUND 3, GAP 1, RETRY 1, SKIPPED 1, `CLEAN_STUCK` 0, `BLOCKED_WAIT` 0, `NO_START` 0, `CLEAN_HOME` 0.
- 판정(6.5절): 물건 앞에서 멈춤 · 남은 구간 건너뜀 · `CLEAN_LAPS_END` · `CLEAN_STUCK` 0은 됨. "치운 뒤 다시 시도 줄이 모두 끝남 · `CLEAN_SKIPPED` 없음"은 물건을 치우지 않아 해당 없음. 닿음: 사용자가 보고 "잘 된다"(닿음 말 없음).
- 멈춘 자리와 장애물 사이: 멈춘 로봇 중심에서 본 치명 칸까지 0.17 ~ 0.29 m(줄자 측정 없음).
- 집으로 가는 길: 다시 시도가 장애물 서쪽 (1.226, 0.237)에서 끝나 집 길이 장애물을 지나지 않았다. 그래서 3단계의 집 복귀 막힘(back_nav 거절)은 이 판에서 나올 자리가 없었다.

## 내리기

- 관제 Ctrl+C 뒤 `stop.sh` rc 1(`joint_state_publisher` 30034가 20 s 넘게 남음, 키트 결함 오늘 다섯 번째), bag 내림 rc 0. 바로 뒤 `pode_ps` 세 대 "스택 없음"(`stop_1214_s4_ca2.log`).

## 파일

- `prep4.sh` · `fleet4.sh` · `env4.sh` · `ev.py`, 실행 로그 `prep_1214_s4_ca2.log` · `fleet_1214_s4_ca2.out` · `stop_1214_s4_ca2.log`, 집계 `ev_1214_s4_ca2.txt`, Codex 검토 `codex_scripts.log` · `codex_fix.log`(두 번째 검토의 남은 지적 셋 가운데 관제 쪽 표지 지움 확인만 고침, IDLE 기한 · 내림 rc는 판에 닿지 않아 그대로).
- 관제 기록 `../runs/fleet_1214_s4_ca2.jsonl` · `../runs/fleet_params_1214_s4_ca2.yaml` · `../runs/cleaner_solo_pode2.yaml`, 로봇 launch 로그 `../robot/1214_s4_ca2/`. bag 원본(38 MB)은 학원 PC `$A3D/robot/1214_s4_ca2_pode2`에만.
