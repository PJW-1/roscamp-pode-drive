# 12-10 실물 자료에 돌린 결과

정의는 `definition.md`(이 결과보다 먼저 커밋). 도구는 `results/2026-12-10/mppi_a3_real/scripts/turn_stop_count.py`.
자료는 `results/2026-12-10/mppi_a3_real/`의 `summary/*.csv`(구간 창)와 `motion/<TAG>`(cmd_vel · odom).

## 명령

`results/2026-12-10/mppi_a3_real` 안에서 아래 짝 여섯 개를 돌렸다(`python3 scripts/turn_stop_count.py --summary summary/<요약>.csv --motion motion/<TAG>`).

| 요약 | motion |
|---|---|
| a3g_abba_mppi_navfn · a3g_abba_rpp_navfn | 1210_navfn_a3g_abba |
| a3g_full_mppi_navfn | 1210_navfn_a3g_full |
| abba_mppi_navfn | 1210_navfn_a3f_abba |
| once_mppi_navfn · once_rpp_navfn | 1210_navfn_a3f_once |

주의: 표의 controller 열이 `FollowPathGoal`인 구간은 RPP다. ABBA의 MPPI 요약에도 return 구간은 RPP(`FollowPathGoal`)로 달렸다.
A3f 세 판(abba · once)은 A3g 이전 설정이라 A3g 판단에는 쓰지 않고 참고로만 낸다.

## 어느 바퀴가 "장애물 옮긴 바퀴"인가

`README_real_1210.md`에서 찾은 것은 둘이다.

- **A3g ABBA 3바퀴째(RPP, 구간 9 ~ 12)**: 사용자가 장애물을 하나 더 두었다(README 98행, 사용자 말 "3번째 바퀴에서는 내가 임의로 장애물 한번 둬봤어"). 이 바퀴는 판정에서 뺀 바퀴다.
- **A3g 한 바퀴(`a3g_full`, 구간 0 ~ 3)**: 사용자가 동적 장애물을 넣었다(README 96행). 언제 어디에 넣었는지는 기록에 없다.

"옮긴"이라는 말과 정확히 짝지을 기록은 README에 없다. 사용자 관찰이 어느 바퀴였는지는 사용자에게 확인이 필요하다.

## 요약(가던 중 회전 = 길이 0.3 s 이상, 출발 · 도착 회전 제외)

| 바퀴 | 구간 | 가던 중 회전(≥0.3 s) | 모든 조각 수 | 조각 길이 합 s | 0.5 s 멈춤 |
|---|---|---|---|---|---|
| A3g ABBA 3바퀴째 RPP(장애물 추가) | 9 trip | 1 | 1 | 0.4 | 0 |
| | 10 cart | 0 | 2 | 0.3 | 0 |
| | 11 return | 2 | 6 | 2.7 | 1 |
| | 12 trip | 3 | 7 | 3.4 | 0 |
| | 합(9 ~ 12) | 6 | 16 | 6.8 | 1 |
| A3g 한 바퀴 MPPI(동적 장애물) | 0 trip | 0 | 0 | 0 | 0 |
| | 1 cart | 4 | 4 | 5.2 | 0 |
| | 2 return | 0 | 0 | 0 | 0 |
| | 3 trip | 3 | 3 | 3.8 | 0 |
| | 합(0 ~ 3) | 7 | 7 | 9.0 | 0 |
| A3g ABBA 2바퀴째 RPP(장애물 3개만, 구간 5 ~ 8) | 합 | 4 | 9 | 2.6 | 0 |
| A3g ABBA MPPI 구간(1 ~ 4 · 13 ~ 16, return은 RPP) | 8구간 모두 | 0 | 0 ~ 3(return만) | 0.8 합 | 0 |

조각 길이는 명령 표본 시각 차이다(끝 표본 t - 시작 표본 t).

### 구간별 조각 길이(참고, 도구 밖에서 뽑은 값)

구간 시작 기준 시각(s)과 조각 길이(s). 도구와 같은 조각 정의(`rot_pieces`)와 tf · tl 규칙으로 뽑았다.

- A3g 한 바퀴, 구간 1 cart: (4.0, 1.71) (13.5, 1.07) (16.2, 1.17) (23.4, 1.20). 구간 3 trip: (4.8, 1.35) (10.8, 1.22) (14.2, 1.19).
- A3g ABBA RPP 구간 11 return: (6.9, 0.25) (7.2, 1.66) (13.6, 0.10) (14.5, 0.16) (15.5, 0.10) (16.2, 0.44). 구간 12 trip: (2.4, 0.05) (3.6, 1.90) (6.4, 0.30) (7.6, 0.45) (9.0, 0.00) (9.6, 0.15) (11.2, 0.60).

## 사용자 관찰과 비교

사용자 관찰: "장애물 옮긴 바퀴 구간마다 가던 중 제자리 회전 4 ~ 5번, 한 번에 1 ~ 3 s".

- **A3g 한 바퀴(동적 장애물)**: 구간 1(cart)이 회전 4번, 한 번에 1.07 ~ 1.71 s. 구간 3(trip)은 3번, 1.19 ~ 1.35 s. 사용자 관찰의 "4 ~ 5번, 1 ~ 3 s"와 **구간 1은 맞고**, 구간 3은 한 번 모자라며, 구간 0 · 2(return)에는 가던 중 회전이 0이다. "구간마다"가 아니라 일부 구간에서만 나타난다.
- **A3g ABBA 3바퀴째(RPP, 장애물 추가)**: 구간별 회전 1 · 0 · 2 · 3번이고 대부분 1 s 미만이다. 1 s를 넘는 조각은 구간 11에 하나(1.66 s)와 구간 12에 하나(1.90 s)뿐이다. 사용자 관찰과 **맞지 않는다**.
- 도구가 세지 못하는 것: `is_rot`은 v가 정확히 0.0이고 w가 0이 아닌 명령만 회전으로 본다. 사용자가 본 "제자리 회전"에 v가 아주 작은 양수나 RotationShim이 만든 짧은 정지 · 재시작이 섞여 있었다면 조각이 쪼개지거나 빠졌을 것이다(추측, cmd 파형은 확인하지 않음).
- 0.5 s 멈춤은 A3g ABBA RPP 구간 11에서 한 번 나왔고 나머지는 0이다. odom 끊김 주석은 하나도 없다.
- 맞추려고 정의를 바꾸지 않았다.

## 전체 출력

```
### a3g_abba_mppi_navfn + 1210_navfn_a3g_abba
| idx | kind | 구간 | controller | 가던 중 회전(≥0.3 s) | 모든 조각 수 | 조각 길이 합 s | 0.5 s 멈춤 | 주석 |
|---|---|---|---|---|---|---|---|---|
| 1 | trip | O_OUT→E-3 | FollowPathMPPI_G_settle_A3_e_f_g | 0 | 0 | 0 | 0 |  |
| 2 | cart | E-3→Q2 | FollowPathMPPI_G_settle_A3_e_f_g | 0 | 0 | 0 | 0 |  |
| 3 | return | Q2→E-3 | FollowPathGoal | 0 | 3 | 0.5 | 0 |  |
| 4 | trip | E-3→O_OUT | FollowPathMPPI_G_settle_A3_e_f_g | 0 | 0 | 0 | 0 |  |
| 13 | trip | O_OUT→E-3 | FollowPathMPPI_G_settle_A3_e_f_g | 0 | 0 | 0 | 0 |  |
| 14 | cart | E-3→Q2 | FollowPathMPPI_G_settle_A3_e_f_g | 0 | 0 | 0 | 0 |  |
| 15 | return | Q2→E-3 | FollowPathGoal | 0 | 3 | 0.3 | 0 |  |
| 16 | trip | E-3→O_OUT | FollowPathMPPI_G_settle_A3_e_f_g | 0 | 0 | 0 | 0 |  |

| kind | 구간 수 | 회전 합 | 회전 평균 | 모든 조각 합 | 조각 길이 합 s | 멈춤 합 | 멈춤 평균 |
|---|---|---|---|---|---|---|---|
| trip | 4 | 0 | 0.00 | 0 | 0.0 | 0 | 0.00 |
| cart | 2 | 0 | 0.00 | 0 | 0.0 | 0 | 0.00 |
| return | 2 | 0 | 0.00 | 6 | 0.8 | 0 | 0.00 |

### a3g_abba_rpp_navfn + 1210_navfn_a3g_abba
| idx | kind | 구간 | controller | 가던 중 회전(≥0.3 s) | 모든 조각 수 | 조각 길이 합 s | 0.5 s 멈춤 | 주석 |
|---|---|---|---|---|---|---|---|---|
| 5 | trip | O_OUT→E-3 | FollowPathGoal | 0 | 2 | 0.1 | 0 |  |
| 6 | cart | E-3→Q2 | FollowPathGoal | 1 | 2 | 0.6 | 0 |  |
| 7 | return | Q2→E-3 | FollowPathGoal | 3 | 4 | 1.8 | 0 |  |
| 8 | trip | E-3→O_OUT | FollowPathGoal | 0 | 1 | 0.1 | 0 |  |
| 9 | trip | O_OUT→E-3 | FollowPathGoal | 1 | 1 | 0.4 | 0 |  |
| 10 | cart | E-3→Q2 | FollowPathGoal | 0 | 2 | 0.3 | 0 |  |
| 11 | return | Q2→E-3 | FollowPathGoal | 2 | 6 | 2.7 | 1 |  |
| 12 | trip | E-3→O_OUT | FollowPathGoal | 3 | 7 | 3.4 | 0 |  |

| kind | 구간 수 | 회전 합 | 회전 평균 | 모든 조각 합 | 조각 길이 합 s | 멈춤 합 | 멈춤 평균 |
|---|---|---|---|---|---|---|---|
| trip | 4 | 4 | 1.00 | 11 | 4.0 | 0 | 0.00 |
| cart | 2 | 1 | 0.50 | 4 | 0.9 | 0 | 0.00 |
| return | 2 | 5 | 2.50 | 10 | 4.5 | 1 | 0.50 |

### a3g_full_mppi_navfn + 1210_navfn_a3g_full
| idx | kind | 구간 | controller | 가던 중 회전(≥0.3 s) | 모든 조각 수 | 조각 길이 합 s | 0.5 s 멈춤 | 주석 |
|---|---|---|---|---|---|---|---|---|
| 0 | trip | O_OUT→E-3 | FollowPathMPPI_G_settle_A3_e_f_g | 0 | 0 | 0 | 0 |  |
| 1 | cart | E-3→Q2 | FollowPathMPPI_G_settle_A3_e_f_g | 4 | 4 | 5.2 | 0 |  |
| 2 | return | Q2→E-3 | FollowPathMPPI_G_settle_A3_e_f_g | 0 | 0 | 0 | 0 |  |
| 3 | trip | E-3→O_OUT | FollowPathMPPI_G_settle_A3_e_f_g | 3 | 3 | 3.8 | 0 |  |

| kind | 구간 수 | 회전 합 | 회전 평균 | 모든 조각 합 | 조각 길이 합 s | 멈춤 합 | 멈춤 평균 |
|---|---|---|---|---|---|---|---|
| trip | 2 | 3 | 1.50 | 3 | 3.8 | 0 | 0.00 |
| cart | 1 | 4 | 4.00 | 4 | 5.2 | 0 | 0.00 |
| return | 1 | 0 | 0.00 | 0 | 0.0 | 0 | 0.00 |

### abba_mppi_navfn + 1210_navfn_a3f_abba
| idx | kind | 구간 | controller | 가던 중 회전(≥0.3 s) | 모든 조각 수 | 조각 길이 합 s | 0.5 s 멈춤 | 주석 |
|---|---|---|---|---|---|---|---|---|
| 1 | trip | O_OUT→E-3 | FollowPathMPPI_G_settle_A3_e_f | 1 | 1 | 0.8 | 0 |  |
| 2 | cart | E-3→Q2 | FollowPathMPPI_G_settle_A3_e_f | 1 | 1 | 0.4 | 0 |  |
| 3 | return | Q2→E-3 | FollowPathGoal | 1 | 1 | 0.4 | 0 |  |
| 4 | trip | E-3→O_OUT | FollowPathMPPI_G_settle_A3_e_f | 1 | 1 | 1.0 | 0 |  |

| kind | 구간 수 | 회전 합 | 회전 평균 | 모든 조각 합 | 조각 길이 합 s | 멈춤 합 | 멈춤 평균 |
|---|---|---|---|---|---|---|---|
| trip | 2 | 2 | 1.00 | 2 | 1.8 | 0 | 0.00 |
| cart | 1 | 1 | 1.00 | 1 | 0.4 | 0 | 0.00 |
| return | 1 | 1 | 1.00 | 1 | 0.4 | 0 | 0.00 |

### once_mppi_navfn + 1210_navfn_a3f_once
| idx | kind | 구간 | controller | 가던 중 회전(≥0.3 s) | 모든 조각 수 | 조각 길이 합 s | 0.5 s 멈춤 | 주석 |
|---|---|---|---|---|---|---|---|---|
| 0 | trip | O_OUT→E-3 | FollowPathMPPI_G_settle_A3_e_f | 2 | 2 | 1.9 | 0 |  |
| 1 | cart | E-3→Q2 | FollowPathMPPI_G_settle_A3_e_f | 7 | 7 | 9.0 | 0 |  |
| 2 | return | Q2→E-3 | FollowPathGoal | 0 | 0 | 0 | 0 |  |
| 3 | trip | E-3→O_OUT | FollowPathMPPI_G_settle_A3_e_f | 1 | 1 | 0.6 | 0 |  |

| kind | 구간 수 | 회전 합 | 회전 평균 | 모든 조각 합 | 조각 길이 합 s | 멈춤 합 | 멈춤 평균 |
|---|---|---|---|---|---|---|---|
| trip | 2 | 3 | 1.50 | 3 | 2.5 | 0 | 0.00 |
| cart | 1 | 7 | 7.00 | 7 | 9.0 | 0 | 0.00 |
| return | 1 | 0 | 0.00 | 0 | 0.0 | 0 | 0.00 |

### once_rpp_navfn + 1210_navfn_a3f_once

(12-12 고침: 처음 판은 구간 4의 0.300 s 조각을 1.8e9 s 크기 시각의 float 뺄셈 오차(0.29999995 s) 때문에 놓쳐 0으로 적었다. 경계 여유를 1e-6 s로 넓힌 뒤 1로 바뀌었다. 다른 다섯 짝의 표는 다시 돌려 같음을 확인했다.)
| idx | kind | 구간 | controller | 가던 중 회전(≥0.3 s) | 모든 조각 수 | 조각 길이 합 s | 0.5 s 멈춤 | 주석 |
|---|---|---|---|---|---|---|---|---|
| 4 | trip | O_OUT→E-3 | FollowPathGoal | 1 | 1 | 0.3 | 0 |  |
| 5 | cart | E-3→Q2 | FollowPathGoal | 0 | 2 | 0.2 | 0 |  |
| 6 | return | Q2→E-3 | FollowPathGoal | 0 | 4 | 0.4 | 0 |  |
| 7 | trip | E-3→O_OUT | FollowPathGoal | 0 | 1 | 0.1 | 0 |  |

| kind | 구간 수 | 회전 합 | 회전 평균 | 모든 조각 합 | 조각 길이 합 s | 멈춤 합 | 멈춤 평균 |
|---|---|---|---|---|---|---|---|
| trip | 2 | 1 | 0.50 | 2 | 0.4 | 0 | 0.00 |
| cart | 1 | 0 | 0.00 | 2 | 0.2 | 0 | 0.00 |
| return | 1 | 0 | 0.00 | 4 | 0.4 | 0 | 0.00 |

```
