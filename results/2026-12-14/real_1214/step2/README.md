# 12-14 실물 2단계: A3g 재확인 (pode2 혼자, C 8e95427a, 12-10 도구 run_a3g.sh 그대로)

- TAG 1214_navfn_a3g_abba, 11:55:08 시작 ~ 12:04:14 멈춤. 배터리 88.9 % 7.514 V, 시작 판정 G12 · G11 합격(score 0.95)
- 순서 A3g · RPP · RPP · A3g · A3g · RPP, 칸마다 3묶음 계획. 구간 0 ~ 18 SUCCEEDED, **구간 19(셋째 A3g 묶음의 return Q2 → E-3, FollowPathGoal = RPP, 판정 밖) ABORTED 41.1 s** → 도구가 멈춤
- 마친 묶음: A3g 2묶음 + 셋째 묶음의 trip · cart, RPP 2묶음. 셋째 RPP 묶음은 못 돎 → 2.2절 "3묶음 미만이면 통과로 치지 않음". **판정 상태 = 판 미완**(미달 확정 아님, 다시 돌지는 사용자). 처음 보고에서 "미달"이라 한 것을 고침. 결론은 아래 "다시 돈 판"의 사용자 판단
- 멈춘 controller는 A3g가 아니라 return 구간의 RPP(FollowPathGoal)다. 도구 기본 RETURN=rpp(run_a3.sh 40행, criteria.md "한 묶음" 3번). 문서에 이유는 적혀 있지 않다
- ABORTED 사유(로봇 launch_115516.log): 12:03:40 ~ 12:04:13 RPP "detected collision ahead" 312줄, "Controller patience exceeded" 반복 후 BT abort
  - NavFn 길이 두 장애물 사이 틈(y 0.17 ~ 0.28, x 1.20 ~ 1.46)을 y 0.22 ~ 0.23으로 지나가게 짰고, RPP 충돌 검사가 막혀 섰다. 마지막 길 시작점 (1.46, 0.20)
  - 라이다 최솟값(그 동안): 앞 0.093, 왼쪽 0.104, 오른쪽 0.139 m
  - 12:03:42부터 odom (-0.063, -1.263, 67°)에 섬(map 약 (1.48, 0.20), 고개 약 168°, 틈 입구). 그 자리 몸 외곽은 지역 costmap 막힘 칸에 안 닿음(55장 중 7장 확인 0칸)
  - 같은 자리에서 고개 그대로 4 ~ 8 cm 나가면 몸 왼쪽(남쪽 장애물)이 막힘 칸에 닿고, 고개를 10 ~ 20° 북으로 돌리면 12 ~ 24 cm에서 오른쪽(북쪽 장애물)에 닿음 → FollowPathGoal의 충돌 검사(avoidance.yaml follow_path_goal: use_collision_detection true, 앞보기 0.6 s)가 앞 궤적을 막힘으로 보고 섬. RPP는 다른 궤적을 찾지 않으니 다시 짠 길(같은 길)마다 같은 거절 → patience 초과 반복 → BT ABORTED
  - 1단계 RPP return(같은 구간)은 통과. 12-10 basic2에도 19 cm 틈에서 RPP collision ahead 실패 기록이 있음(README_real_1210.md 10행) → 틈 들어가는 고개에 따라 나는 간헐 멈춤, 시연(RPP+NavFn)에도 해당
- 마친 구간 요약(cell_summary.py, 판정 기준은 criteria.md 그대로, 기록):

| 칸 | 장면 | 성공 | turn_s 평균 | 10 s 멈춤 | 지나침 평균 |
|---|---|---|---|---|---|
| A3g | trip | 5/5 | 4.48 | 0 | 1.8° |
| A3g | cart | 3/3 | 4.82 | 0 | 13.4° |
| RPP | trip | 4/4 | 3.45 | 0 | 9.8° |
| RPP | cart | 2/2 | 3.31 | 0 | 6.5° |

- 기준 4(turn_s ≤ RPP + 1.0 s), 마친 자료만: trip 4.48 > 4.45(0.03 s 넘음, 잡음 수준), cart 4.82 > 4.31(RPP cart 2구간뿐) → 미달 쪽 신호, 확정 아님
- A3g compute_ms p50 14.5 · p95 28.2 · max 52.0 ms(n 1294), 판 끝 74.5 °C, throttled 0x0
- 기록: $A3D/runs/*_1214_navfn_a3g_abba*, bag $A3D/robot/1214_navfn_a3g_abba, 요약 $A3D/summary/1214_navfn_a3g_abba_{mppi,rpp}_navfn.csv, 실행 로그 ~/real_1214/step2/run_a3g.log

## 다시 돈 판: 1214_navfn_a3g_abba_rs (RETURN=same, 12:19:59 ~ 12:27:30)

- 사용자 결정: 돌아오기도 칸 controller로(RETURN=same, A3g 묶음은 return까지 A3g). 12:27 사용자 "2번씩만해" → **칸마다 2묶음으로 줄임**(nav_1214b.md 2.2의 3묶음 → criteria.md의 "2바퀴 이상"). 구간 16 끝난 뒤 Ctrl+C(INT)로 멈춤, 구간 17은 보내지 않음
- 배터리 63.5 % 7.344 V(충전기 뺀 값), 시작 판정 G12 · G11 합격(score 1.00), 판 끝 74.5 °C throttled 0x0
- 구간 0 ~ 16 모두 SUCCEEDED. RPP return 2번(구간 7 · 11)도 틈을 지남
- 정리: stop.sh가 pode_fsm_node(pid 20325)를 남김 → pid로 내림, pode_ps "스택 없음"

| 칸 | 장면 | 성공 | turn_s 평균 | 10 s 멈춤 | 지나침 평균 (잰 수) |
|---|---|---|---|---|---|
| A3g | trip | 4/4 | 4.62 | 0 | 2.4° (7) |
| A3g | cart | 2/2 | 4.73 | 0 | 5.4° (4) |
| RPP | trip | 4/4 | 3.49 | 0 | 17.1° (10) |
| RPP | cart | 2/2 | 3.25 | 0 | 50.8° (4) |

- 미리 정한 기준(criteria.md 1 ~ 5)으로는: 1 성공 통과, 2 접촉 = 사용자 확인, 3 10 s 멈춤 통과, 4 turn_s ≤ RPP + 1.0 넘음(trip 4.62 > 4.49, cart 4.73 > 4.25), 5 지나침 ≤ 15° 통과
- **사용자 판단(12-14 12:3x): A3g가 RPP보다 낫다 → A3g를 쓴다.** RPP가 목표 방향을 크게 지나치므로(cart 50.8°) 기준 4(회전이 1 s 넘게 느림)보다 지나침을 무겁게 본다. 기준 4는 이 판정에서 적용하지 않는다(판 뒤에 바꾼 것, 사용자 결정)
  - 두 판(첫 판 + 다시 돈 판)을 합친 trip · cart: A3g 14구간 지나침 가중 평균 6.1°, 15° 넘은 구간 2개, turn_s 평균 4.63 s / RPP 12구간 지나침 18.3°(91.5° 한 구간을 빼도 12.2°), 15° 넘은 구간 4개, turn_s 평균 3.40 s
  - 시연 프로필 demo_1214.conf는 이미 NAV_CTL=a3g라서 바꿀 것 없음
- 기록만: RPP 지나침이 A3g보다 큼(cart 50.8° vs 5.4°). A3g compute_ms p50 14.1 · p95 26.5 · max 60.5 ms
