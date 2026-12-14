# MPPI(A3f) · RPP 실물 판 결과 (2026-12-10 저녁, pode2)

기준은 `criteria.md`(시연 기준 다섯, 장면마다)와 그 안의 "12-10 저녁 사용자 결정" 절이다. 요약 도구는 `scripts/cell_summary.py`, 구간별 값은 `summary/*.csv`.

## 판과 설정

| 판(TAG) | 시각 | 로봇 코드 | 내용 | 결과 |
|---|---|---|---|---|
| 1210_mppi_navfn_a3f_basic | 18:32 | a9305be9 | 기본 주행(판정 밖) | 구간 1 goal 응답 시간 초과로 실행 안 됨 |
| 1210_mppi_navfn_a3f_basic2 | 18:45 | a9305be9 | 기본 주행(판정 밖) | 19 cm 틈: MPPI 49 s(10 s 멈춤), RPP collision ahead로 실패 |
| 1210_mppi_navfn_a3f_basic3 | 19:35 | fb28a2e2 | 기본 주행(판정 밖) | local 창 1.5(정수 아님)로 controller_server가 뜨지 않음 |
| 1210_mppi_navfn_a3f_basic4 | 19:40 | c9defb04 | 기본 주행(판정 밖) | 5/5 성공, 틈 MPPI 23.6 s · RPP 17.6 s |
| 1210_navfn_a3f_abba | 19:51 | c9defb04 | 판정 판(ABBA 6묶음 계획) | MPPI 1묶음 뒤 칸 사이 70 °C 검사에서 멈춤(사용자 동의로 끊음) |
| 1210_navfn_a3f_once | 20:08 | c9defb04 | 판정 판 한 번 더(O_OUT 시작, MPPI 1 → RPP 1, 78 °C) | 8/8 성공 |

- costmap 조정(사용자 결정, 시뮬 없이): local 칸 1.25 cm · 창 2 m, 전역 지도 1 cm(arena_v7_a1), 전역 발자국 11.2 cm 정사각형 + 여유 0.01.
- 장애물: 사용자가 놓은 3개, 판 내내 같은 자리. 그중 하나가 E-3 ↔ Q2 통로에서 벽과 19 cm 틈을 남김(실제 몸 여유 한쪽 약 2 cm, 사용자 측정).
- 판정 자료: MPPI 2묶음(abba 1 + once 1), RPP 1묶음(once). 원래 칸마다 3묶음에서 줄었다(사용자 결정, 느슨해짐).
- 배터리: abba 앞 48 %대, once 앞 33 %(실행서 시작 기준 50 % 아래, 사용자가 알고 시작).
- 온도: once 칸 앞 MPPI 67.6 °C, RPP 72.0 °C(문턱 78 °C), 끝 68.6 °C. 쓰로틀 0x80000(지난 soft limit 표지, 지금 쓰로틀 아님).

## 구간별 (판정 칸)

| 판 | 칸 | 구간 | 장면 | turn_s | 10 s 멈춤 | 지나침 평균 (잰 수) | keeper 바꿈 | 접촉 |
|---|---|---|---|---|---|---|---|---|
| abba | mppi | O_OUT→E-3 | trip | 5.3 | 아니오 | 36.4° (2) | 0 | 없음(사용자 확인) |
| abba | mppi | E-3→Q2 | cart | 3.5 | 아니오 | 22.8° (2) | 0 | 없음(사용자 확인) |
| abba | mppi | E-3→O_OUT | trip | 2.4 | 아니오 | 37.0° (2) | 0 | 없음(사용자 확인) |
| once | mppi | O_OUT→E-3 | trip | 7.3 | 아니오 | 14.7° (3) | 0 | 없음(사용자 확인) |
| once | mppi | E-3→Q2 | cart | 9.5 | 아니오 | 5.4° (8) | 0 | 없음(사용자 확인) |
| once | mppi | E-3→O_OUT | trip | 2.1 | 아니오 | 19.8° (2) | 0 | 없음(사용자 확인) |
| once | rpp | O_OUT→E-3 | trip | 5.6 | 아니오 | 6.3° (2) | 0 | 없음(사용자 확인) |
| once | rpp | E-3→Q2 | cart | 2.8 | 아니오 | 65.5° (3) | 0 | 없음(사용자 확인) |
| once | rpp | E-3→O_OUT | trip | 1.5 | 아니오 | 12.2° (2) | 0 | 없음(사용자 확인) |

- 모든 구간 Nav2 SUCCEEDED, 끝 거리 0.10 m 안. 되돌아오기(Q2→E-3, RPP)는 판정 밖.
- 요약 도구의 "모르는 값 · 알림"은 두 판 모두 없음(cmd · 자세 표본 틈 없음).
- keeper 경로 바꿈 0, 출발 직후 0.

## 판정 (mppi_navfn, 장면마다)

| 항목 | trip | cart |
|---|---|---|
| 1 성공 전부 | 4/4 통과 | 2/2 통과 |
| 2 접촉 0 | 0 통과(사용자 확인) | 0 통과(사용자 확인) |
| 3 10 s 멈춤 0 | 0 통과 | 0 통과 |
| 4 turn_s ≤ RPP + 1.0 s | 4.28 ≤ 3.55 + 1.0 = 4.55 통과 | **6.50 > 2.80 + 1.0 = 3.80 미달** |
| 5 지나침 평균 ≤ 15° | **25.6° (9) 미달** | 8.9° (10) 통과 |

- 결론: **mppi_navfn 실물 시연 기준 미달**(cart 4번, trip 5번). 판 전 규칙대로 **시연은 RPP+NavFn**이다.
- 접촉(2번): 두 판 모두 없음(사용자 눈으로 확인, MPPI · RPP 모든 구간). RPP 칸도 접촉 0이다.
- 한계: 묶음 수가 적다(MPPI 2, RPP 1). RPP 기준값 4번은 1묶음(trip 2구간, cart 1구간)에서 나왔다. cart turn_s의 MPPI 9.5 s는 19 cm 틈에서 머뭇거린 시간이 제자리 회전으로 잡힌 것이다.
- 지나침 값은 `cell_summary.py`의 알려진 미해결 지적(명령 틈을 건너 회전과 주행을 한 넘김으로 이을 수 있음)의 영향을 받을 수 있으나, 이 두 판에는 명령 틈 알림이 없다.

## RPP 시연 설정 후보: 좁은 틈 costmap (키트 c9defb04)

오늘 판에 쓴 costmap 설정을 RPP+NavFn 시연 설정 후보로 둔다(main 병합 · 배포는 사용자 결정 뒤).

| 항목 | 바꾸기 전 | 후보 | 파일 |
|---|---|---|---|
| local costmap 칸 | 0.025 m | **0.0125 m** | `pode/pode_nav_config/params/nav2_params.yaml` |
| local costmap 창 | 3 m | **2 m**(Nav2는 정수 m만 받음) | 같음 |
| 전역 지도(Nav2 costmap) | `arena_v7_a` 2.5 cm | **`arena_v7_a1` 1 cm**(같은 진열대 커밋 7347ba98) | `tools/real_pode/real_pode.launch.py` |
| 전역 발자국 | 12 cm 정사각형 + 여유 0.01(inscribed 0.07) | **11.2 cm 정사각형**(실제 몸 폭) + 여유 0.01(inscribed 0.066) | `nav2_params.yaml` |

- **까닭:** 사용자가 놓은 장애물이 E-3 ↔ Q2 통로에 벽과 19 cm 틈을 남겼다(실제 몸 여유 한쪽 약 2 cm, 사용자 측정). 2.5 cm 칸에서는 라이다 점 하나가 칸 전체를 치명으로 칠해 장애물이 최대 2.5 cm 부풀고, 계획기가 보는 몸은 14 cm라 로봇 중심이 설 수 있는 줄이 한 칸이었다. MPPI는 그 틈에서 10 s 넘게 머뭇거렸고, RPP는 "collision ahead"로 32 s 서 있다가 실패했다(기본 주행 2회차).
- 발자국을 다각형(poly)으로 하지 않은 까닭: 앞 변이 회전 중심에서 0.040 m라 inscribed가 몸 반폭(0.056)보다 작아져 옆으로 너무 붙는다.
- inflation(반경 0.15 · 기울기 15)은 그대로다. 그 자리에서 inflation을 0.20 ~ 0.30으로 넓혀도 NavFn 경로가 같았다(다른 길이 없음, bag costmap으로 다시 계산).
- **효과(같은 장애물 자리):**

| 구간 | 바꾸기 전(basic2) | 바꾼 뒤 |
|---|---|---|
| E-3 → Q2 틈, MPPI | 49.0 s, 10 s 멈춤 | 23.6 s(basic4) · 16.6 s(abba) · 28.8 s(once), 10 s 멈춤 0 |
| Q2 → E-3 틈, RPP | 45.3 s 뒤 ABORTED(collision ahead 288줄) | 17.6 s · 18.4 s · 17.5 s · 16.8 s 모두 성공, collision ahead 0 |
| E-3 → Q2 틈, RPP | (돌지 않음) | 15.1 s 성공(once) |

- **Pi 4 CPU(`robot/cpu_<TAG>.csv`, 판 전체 평균):**

| 판 | 보드 CPU | component_container | pode_fsm | MPPI 계산 p50 / p95 / 최대(50 ms 넘음) |
|---|---|---|---|---|
| basic2(바꾸기 전) | 69.6 % | 109.7 % | 51.1 % | 13.7 / 25.3 / 50.1 ms (1) |
| basic4(바꾼 뒤) | 67.7 % | 112.7 % | 45.9 % | 14.1 / 29.6 / 64.6 ms (3) |
| once(바꾼 뒤) | 70.3 % | 113.3 % | 48.1 % | 15.5 / 31.7 / 74.5 ms (4) |

  - 보드 CPU와 container는 거의 같다(container +3 %p 안팎). MPPI 계산 시간 꼬리는 늘었다(p95 +4 ~ 6 ms, 50 ms 넘는 호출 1 → 3 ~ 4). RPP 시연에는 MPPI가 돌지 않는다.
  - 온도: 스택이 켜진 채 몇 분이면 72 ~ 76 °C까지 오른다(바꾸기 전 basic2 최고 74.0 °C). costmap 조정 탓이 아니다.
- **느슨해진 안전 여유:** 계획기 장애물 거리 0.07 → 0.066 m, 칸 부풂 최대 2.5 → 1.25 cm(local) · 1 cm(전역). 시뮬 비교 없이 실물로 바로 정했다(사용자 결정).

## A3g 거르기 판 (12-10 20:44 ~ 20:58, 사용자 예외: 시뮬 전 실물)

A3g = A3f + RotationShim `angular_dist_threshold` 0.25 → 0.5(블록 `FollowPathMPPI_G_settle_A3_e_f_g`). 키트 b4b50866(c9defb04의 좁은 틈 costmap + A3g 블록), pode2, 같은 장애물 3개. 규칙은 `criteria.md`의 "A3g 거르기 판" 절이다.

| 판 | TAG | 구성 | 시작 판정 | 배터리 |
|---|---|---|---|---|
| ABBA | `1210_navfn_a3g_abba` | P-1에서 띄움, A3g · RPP · RPP · A3g(4바퀴째 뒤 사용자 지시로 멈춤, 계획 6바퀴) | G12 · G11 합격(score 0.86) | 시작 40.9 %(사용자 결정으로 50 % 문턱 풂), 끝 14.7 % |
| 한 바퀴 | `1210_navfn_a3g_full` | O_OUT에서 띄움, 네 구간 모두 A3g(`RETURN=same`), 사용자가 동적 장애물을 넣음 | G12 합격(G11은 O_OUT 출발이라 쓰지 않음) | 시작 24.3 % |

- ABBA 3바퀴째(RPP, 구간 9 ~ 12)에는 사용자가 장애물을 하나 더 두었다. 구간 11(RPP return)에서 "collision ahead" 30줄(20:50:09 ~ 11, 약 2 s 멈춤)과 keeper 길 바꿈 2번이 남았고 구간 12는 9.6 s → 16.7 s였다. **이 바퀴는 판정에서 뺀다**(장애물 자리 조건이 다름). 넣어도 판정은 같다(아래). 사용자 말("3번째 바퀴에서는 내가 임의로 장애물 한번 둬봤어")로는 3바퀴째에만 두었다. 4바퀴째(구간 13 · 14 · 16) 시간 13.5 · 17.6 · 10.1 s가 1바퀴째 12.8 · 16.2 · 10.3 s와 거의 같아 치운 것과 맞지만, 치웠다는 사용자 확인은 받지 않았다.
- 구간별 값: `summary/a3g_abba_mppi_navfn.csv` · `a3g_abba_rpp_navfn.csv` · `a3g_full_mppi_navfn.csv`(같은 이름 .md는 `cell_summary.py` 출력).

### 구간 (ABBA, 판정에 쓰는 바퀴)

| 구간 | controller | 장면 | 걸린 시간 s | turn_s | 10 s 멈춤 | 지나침 평균 (잰 수) | keeper 바꿈 | 접촉 |
|---|---|---|---|---|---|---|---|---|
| 1 | A3g | trip O_OUT→E-3 | 12.8 | 4.8 | 아니오 | 0.0° (1) | 0 | 없음(사용자 확인) |
| 2 | A3g | cart E-3→Q2 | 16.2 | 2.9 | 아니오 | 0.0° (1) | 0 | 없음(사용자 확인) |
| 4 | A3g | trip E-3→O_OUT | 10.3 | 1.6 | 아니오 | 0.0° (1) | 0 | 없음(사용자 확인) |
| 13 | A3g | trip O_OUT→E-3 | 13.5 | 5.4 | 아니오 | 2.8° (1) | 0 | 없음(사용자 확인) |
| 14 | A3g | cart E-3→Q2 | 17.6 | 3.1 | 아니오 | 0.0° (1) | 0 | 없음(사용자 확인) |
| 16 | A3g | trip E-3→O_OUT | 10.1 | 1.6 | 아니오 | 0.0° (1) | 0 | 없음(사용자 확인) |
| 5 | RPP | trip O_OUT→E-3 | 13.8 | 5.3 | 아니오 | 9.0° (3) | 0 | 없음(사용자 확인) |
| 6 | RPP | cart E-3→Q2 | 16.7 | 3.6 | 아니오 | 3.2° (3) | 0 | 없음(사용자 확인) |
| 8 | RPP | trip E-3→O_OUT | 9.6 | 1.5 | 아니오 | 0.5° (2) | 0 | 없음(사용자 확인) |

return 구간(3 · 7 · 15, 모두 RPP)은 판정 밖이다. 성공했고 10 s 멈춤은 없다.

### 판정 (criteria.md 시연 기준 다섯, 장면마다)

| 기준 | trip | cart |
|---|---|---|
| 1 성공 | 4/4 통과 | 2/2 통과 |
| 2 접촉 0 | 0 통과(사용자 확인) | 0 통과(사용자 확인) |
| 3 10 s 멈춤 0 | 0 통과 | 0 통과 |
| 4 turn_s 평균 ≤ RPP 평균 + 1.0 s | 3.35 ≤ 3.40 + 1.0 통과 | 3.00 ≤ 3.60 + 1.0 통과 |
| 5 지나침 평균 ≤ 15° | 0.7° (4) 통과 | 0.0° (2) 통과 |

- **A3g는 이 거르기 판에서 실물 기준 다섯을 채웠다.** 규칙대로 시연은 RPP+NavFn 그대로이고, 월요일(12-14)에 2바퀴 이상 다시 확인해 통과하면 그때 바꾼다.
- **묶음 수가 기준 기본보다 적다:** 계획은 칸마다 3묶음(6바퀴)이었으나 사용자가 4바퀴째를 마지막으로 정해(20:51) A3g 2묶음 · RPP 2묶음만 돌았고, RPP는 3바퀴째를 빼 1묶음으로 판정했다. 오늘 A3f 판정도 MPPI 2묶음이었지만 기준 기본(3묶음)보다 적은 것은 같다. 월요일 재확인은 칸마다 3묶음 이상을 채운다.
- 3바퀴째(구간 9 ~ 12)를 넣어도 RPP 평균은 trip 4.58 s · cart 3.40 s라 결론이 같다.
- 같은 날 A3f와 견주면(같은 키트 · 같은 장애물): trip turn_s 4.28 → 3.35 s, 지나침 25.6° (9) → 0.7° (4) · cart turn_s 6.50 → 3.00 s, 지나침 8.9° (10) → 0.0° (2). 잰 수(shim → MPPI 넘김 수)가 구간마다 1로 줄었다. 새 경로마다 shim이 0.25 rad에서 다시 끼어든다는 사용자 판단과 맞는다.

### 한 바퀴 A3g만 (판정 밖, 사용자 동적 장애물)

| 구간 | 장면 | 걸린 시간 s | turn_s | 10 s 멈춤 | 지나침 평균 (잰 수) | keeper 바꿈 |
|---|---|---|---|---|---|---|
| 0 | trip O_OUT→E-3 | 12.9 | 5.4 | 아니오 | 0.0° (1) | 0 |
| 1 | cart E-3→Q2 | 33.0 | 8.7 | 아니오 | 0.0° (5) | 1 |
| 2 | return Q2→E-3 (A3g) | 16.1 | 4.6 | 아니오 | 0.0° (1) | 0 |
| 3 | trip E-3→O_OUT | 22.6 | 6.9 | 아니오 | 6.1° (4) | 0 |

- 네 구간 모두 성공했고 10 s 멈춤은 없다. 접촉은 사용자 값을 기다린다. 동적 장애물을 언제 · 어디에 넣었는지는 기록에 없어 구간 1 · 3이 길어진 까닭을 장애물과 짝짓지 않았다.
- return을 A3g로 돌면 지나침 0.0° (1)이다. 같은 판들의 RPP return은 MPPI 묶음 안에서 48.5° (4) · 45.0° (4), RPP 묶음 안에서 9.0° (5) · 8.7° (7)이었다(기록만).

### 사용자 관찰 (판 중)

- MPPI가 생각보다 괜찮지만 **장애물 옆을 지날 때 감속**한다(멈칫). shim 문턱과는 다른 현상이다. 추측: local costmap inflation(반경 0.15 m, 기울기 3.0)이 장애물 둘레 15 cm를 비용 181 ~ 252로 거의 평평하게 칠하고(19 cm 틈 가운데 약 214), CostCritic이 예측 점마다 중심 칸 비용을 더해 느린 궤적이 이긴다. bag의 cmd_vel과 장애물 거리로 아직 확인하지 않았다.

### Pi 4 · 계산 시간 (기록만)

| 판 | 보드 CPU | component_container | A3g 계산 p50 / p95 / 최대 (50 ms 넘음) | 블록 앞 온도 |
|---|---|---|---|---|
| ABBA | 71.6 % | 113.5 % | 13.6 / 28.5 / 61.0 ms (2) | 61.8 ~ 73.0 °C |
| 한 바퀴 | 69.4 % | 115.7 % | 15.9 / 28.7 / 50.4 ms (1) | 64.2 °C(시작) |

### 한계

- 배터리가 낮은 판이다(40.9 % → 14.7 %). 낮은 전압이 바퀴 응답에 준 영향은 따로 보지 않았다.
- A3g 판정 바퀴는 2바퀴(trip 4 · cart 2 구간)다. 월요일 재확인이 이 수를 늘린다.

### 장애물 옆 감속: 첫 확인 (bag에서 뽑은 CSV, 기록만)

`scripts/speed_vs_clearance.py`로 controller마다 "라이다 최솟값(전 방향, base_link 기준)" 구간별 명령 전진 속도 평균(m/s, 표본 수)을 냈다. 주행 중(cmd vx > 0.01)만 센다.

| 판 | controller | < 0.10 m | 0.10 ~ 0.15 | 0.15 ~ 0.20 | 0.20 ~ 0.30 | ≥ 0.30 m |
|---|---|---|---|---|---|---|
| A3g (abba + 한 바퀴) | A3g | 0.105 (212) | **0.086** (630) | 0.104 (575) | 0.112 (228) | 0.119 (99) |
| | RPP | 0.116 (181) | 0.108 (434) | 0.103 (869) | 0.101 (189) | 0.112 (67) |
| A3f (abba + once) | A3f | 0.097 (92) | 0.099 (209) | 0.105 (289) | 0.114 (169) | 0.119 (74) |
| | RPP | 0.119 (94) | 0.110 (279) | 0.102 (575) | 0.103 (108) | 0.117 (36) |

- A3g는 가까운 것이 10 ~ 15 cm에 있을 때 0.086 m/s로, 같은 거리의 RPP 0.108보다 20 % 느리다. 30 cm 넘으면 0.119로 RPP보다 빠르다. 사용자가 본 "장애물 옆 감속"과 맞는 방향이다.
- 한계: 라이다 최솟값은 벽 · 진열대까지 포함한 전 방향 값이라 "장애물 옆"만 골라낸 것이 아니다. 10 cm 아래 칸이 다시 빨라지는 까닭은 보지 않았다. costmap 비용과 맞춰 보는 확인은 bag이 있는 학원 PC에서 한다.

## 지금 상태 · 남은 일 · 집 PC에서 이어 하는 법 (12-10 21시, 학원 PC는 이번 주 마지막)

### 지금 상태

- 브랜치 `exp/mppi-a3-real-2026-12-10`(main에 병합 안 함). 오늘의 주요 커밋: c9defb04 좁은 틈 costmap · b4b50866 A3g 블록과 재전송 뺌 · 479fc2a0 `RETURN=same` · 3ec9b183 요약 안내문 · 4e5b70bf A3g 판정 기록, 그리고 이 절을 더한 커밋.
- 결론: **시연은 RPP+NavFn 확정.** A3f는 실물 기준 미달(cart 4번 · trip 5번). A3g는 거르기 판에서 다섯을 채웠다(묶음 수는 기준보다 적음). 월요일 재확인 전에는 바꾸지 않는다.
- **pode2는 b4b50866(A3g 키트, 좁은 틈 costmap 포함)이 올라간 채로 전원을 끈다.** "배포하지 마" 지시로 main(ab591b4f)으로 되돌리지 않았다. pode1 · pode3는 손대지 않았다.
- 로봇 기록: 오늘 bag 15개와 로그 68개를 모두 학원 PC로 가져왔다(bag 크기는 로봇과 바이트까지 같음). bag은 `robot/<TAG>/`(git 밖, 423 MB)와 `~/real_1210/bags/`에 있다. 파일 하나가 100 MB를 넘어 git에 올리지 않았다. 그 밖의 로그 · CPU · 판 기록은 이 브랜치에 있다: `robot/*.log` · `robot/cpu_*.csv` · `robot/other_runs/`(오후 swap · lattice 판과 A3f 초기 시도 로그) · `runs/`.
- 시작 판정 하루 집계(`~/real_1210/judge.log` 끝 줄): pode2 시작 17번. G12 합격 16 · 판정 못 함 1(basic3, local 창 1.5가 정수가 아니라 controller_server가 뜨지 않음). G11은 센 10번 모두 합격, 안 셈 6(swap 3 · O_OUT 출발 2 · 몸을 P-1에 두지 않은 a3f_deploy 1), 판정 못 함 1.
- 띄운 것: 학원 PC의 discovery server · RViz · 실행 창은 모두 내렸다. 무거운 판 잠금은 이 세션이 쥐지 않는다.

### 남은 일 (순서)

1. **월요일(12-14) 학원, A3g 재확인**: `scripts/wrappers/run_a3g.sh`(P-1, ABBA, 칸마다 3묶음, 배터리 50 % 문턱). pode2의 `~/nav2fleet_ws/src/SOURCE_COMMIT`이 b4b50866이면 배포할 것이 없다. 같은 장애물 3개, 판정 기준 그대로. 통과면 시연 controller를 바꾸고, 미달이면 MPPI는 시연 후보에서 닫는다(criteria.md 규칙).
   - 제안(사용자 판단 대기): 동적 장애물 장면을 두 controller에 같은 구간 · 같은 자리 · 같은 시점으로 넣어 통과 · 멈춘 시간 · 접촉 · 구간 시간을 견준다.
   - **12-14 더함: release 키트에서 돌리기.** 월요일 순서(`docs/monday-readme-1214`의 `nav_1214b.md` 2절)는 pode2에 `release/demo-1214b`(코드 4dd5aec36)를 올린 채 이 도구를 쓴다. 읽어서 맞춰 본 것(로봇에서는 아직 안 돌림): 그 키트의 `start.sh`는 `MPPI_A3=g`를 `NAV_CTL=a3g`로 받는다. A3g 블록 값 85개와 `nav2_params.yaml`(좁은 틈 costmap 포함)은 b4b50866과 같다. `bag_record.sh`(`BAG_COSTMAP` · `BAG_IMU` · `BAG_MPPI_A3=g`), `cpu_log.py` 옵션, 로봇 폴더 `~/nav2fleet_real`도 같다.
   - 다른 한 곳: release 키트는 행동 트리 사본 이름을 `nav2_tree_goal_…`로 만든다(12-10 키트는 `nav2_tree_mppi_a3g_…`). 옛 `run_a3.sh`는 이 이름 앞부분을 확인했기 때문에, 첫 칸 goal 전에 "값이 기대와 다르다"로 멈췄을 것이다. 그래서 확인을 **로봇에 있는 그 파일의 `default_controller` 값이 꼭 하나이고 그것이 A3 블록인지**로 바꿨다(방식 `tree`, ssh가 실패하면 멈춤). 두 키트의 행동 트리 셋은 내용이 같고 `default_controller`가 하나씩이며, 키트는 그 값만 A3 블록으로 바꾼다. 이름 대신 내용을 보므로 기준은 느슨해지지 않았다. 시험: `scripts/test_run_a3.py` 65개. 새 시험은 이 브랜치의 길 유지 트리로 만든 실제 사본에 로봇 쪽 grep을 그대로 돌린다: release 이름 + 맞는 내용이면 돎, 기본 트리 · 주석에만 블록 이름 · 한 줄에 값 둘 · 파일 없음 · ssh 실패면 멈춤, 이상한 경로면 로봇에 묻지 않고 멈춤. PC_SIM 갈래(PC 파일을 grep)는 시험이 없다.
2. 재확인 뒤 pode2를 main(ab591b4f)으로 되돌린다(실행서 7.5.5, 사용자 말 뒤). 12-14부터는 월요일 순서대로 release 키트가 올라가므로 이 줄은 그 순서를 따른다.
3. 장애물 옆 감속 원인 확인(위 절): costmap 비용과 cmd_vel을 bag으로 맞춰 본다(학원 PC). 후보는 CostCritic 가중치 낮추기(MPPI만) 또는 local inflation 기울기 3 → 15(RPP도 바뀜). 새 후보(A3h)는 사용자가 정한다.
4. shim 더 줄이기 후보(문턱 0.5 → 1.0, 도착 방향 맞추기 끄기): 진열대 옆 곡선 회전 접촉 위험을 함께 본다. 사용자가 정한다.
5. 마지막 한 바퀴(A3g만, 동적 장애물)의 접촉 값을 사용자에게 받는다(`summary/a3g_full_mppi_navfn.csv`는 "사용자 값 기다림").
6. "RPP 시연 설정 후보"(좁은 틈 costmap)를 main에 넣을지 사용자가 정한다.

### 집 PC에서 이어 하는 법

```bash
cd ~/ros2camp/podedrive_ws/src/roscamp-pode-drive && git fetch origin
git worktree add ../../../wt/mppi-a3-real-1210 exp/mppi-a3-real-2026-12-10   # 이미 있으면 git -C <그 폴더> pull
cd ../../../wt/mppi-a3-real-1210 && source /opt/ros/jazzy/setup.bash
# 시험(로봇 · bag 없이 돎)
python3 -m pytest -q results/2026-12-10/mppi_a3_real/scripts/ pode/pode_nav_config/test/test_nav_config.py \
  tools/test/test_bag_record.py tools/test/test_real_pode.py
# bag 없이 할 수 있는 분석: 판 구간 · 요약 · 움직임 CSV
cd results/2026-12-10/mppi_a3_real
python3 scripts/speed_vs_clearance.py motion/1210_navfn_a3g_abba motion/1210_navfn_a3g_full
```

- bag 없이 볼 수 있는 것: `runs/legs_<TAG>.csv`(구간 시간 · 상태) · `summary/*.csv`(cell_summary 결과) · `motion/<TAG>/`(cmd_vel · odom · AMCL · 라이다 구역 최솟값 · controller 고름, `scripts/export_motion_csv.py`로 뽑음) · `robot/cpu_*.csv`.
- bag이 있어야 하는 것(`cell_summary.py` 다시 돌리기, costmap 비용 확인)은 학원 PC에서 한다.
- 실물 판 도구: `scripts/wrappers/`(env_rb.sh · deploy_a3g.sh · run_a3g.sh · run_a3g_full.sh, 그리고 오늘 A3f 판 기록용 사본 run_abba2.sh · run_once.sh). 학원 PC에서 `scripts/wrappers/run_a3g.sh`로 돌린다(실행 권한 있음). TAG는 `<월일>_navfn_a3g_abba`(월요일이면 1214_…)이고 `RUN_TAG=`로 바꿀 수 있다. 같은 TAG가 `runs/`에 있으면 `run_a3.sh`가 멈춘다. 시작 판정 기록은 `~/real_<월일>/judge.log`, 판 기록은 `run_a3.sh` 위치대로 이 폴더(`results/2026-12-10/mppi_a3_real/runs` · `robot`)에 쌓인다. 학원 PC 경로를 쓰고, `env_rb.sh`는 실행서 브랜치 `docs/real-runbook-2026-12-10`(7caef043, worktree `wt/rw-runbook-1210`)의 stack_check.sh · start_judge.py · kit_check.sh를 부른다. `deploy_a3g.sh`는 배포이므로 사용자 말이 있어야 돌린다.
- `run_a3.sh` 스위치(오늘 더함): `ORDER=abba` · `TEMP_MAX`(≤ 80) · `START=O_OUT` · `RETURN=same` · `MPPI_A3=f|e|g`.
