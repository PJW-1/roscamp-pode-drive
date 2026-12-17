코드 9fed859c3, 물체 세 개, 프로필이 바꾼 관제 키: clean_max_laps=2 dock_front=true clean_edge_every=0 dock_exit_replan=true clean_avoid=true clean_home_dock=true clean_route_legs=true clean_skip_parked=true clean_nav2_avoid=true clean_trim_parked=true clean_avoid_remember=true clean_avoid_near_shelf=true clean_avoid_hold=true clean_avoid_sweep=true clean_hold_eta=true clean_wait_near_m=0 eta_profile=rpp clean_edge_corner_radius_m=0

| seed | 접촉 | 주문 출고 | 위반 | 청소 바퀴 | 격리 | 판정 |
|---|---|---|---|---|---|---|
| 241 | 0 | 4/4 | 0 | 1/2 | 1 | **미달** |
| 242 | 0 | 4/4 | 0 | 2/2 | 0 | 합격 |
| 243 | 0 | 4/4 | 0 | 1/2 | 0 | **미달** |

| seed | 주문 끝 s | 청소 끝 s | 덮은 비율 | 로봇 사이 최소 몸 틈 m | 물체와 최소 틈 m | 양보 | 막힘(STUCK) | 포기한 줄 | 가장자리 다리 끝냄/미룸/포기 | 물체 앞 멈춤 |
|---|---|---|---|---|---|---|---|---|---|---|
| 241 | 360.9 | - | 0.807 | 0.0157 | pode1 0.0645, pode2 0.0313, pode3 0.094 | 52 | 9 | 3 | 0/0/0 | 49 |
| 242 | 192.6 | 575.0 | 0.562 · 0.533 | 0.0449 | pode1 0.094, pode2 0.034, pode3 0.094 | 10 | 0 | 4 | 0/0/0 | 11 |
| 243 | 375.9 | - | 0.780 | 0.0423 | pode1 0.0669, pode2 0.0308, pode3 0.094 | 34 | 13 | 2 | 0/0/0 | 33 |

- seed 241 격리: (1401.3, 'pode2', 'ROBOT_ISOLATED', "STALLED; holds ['HALL']")
