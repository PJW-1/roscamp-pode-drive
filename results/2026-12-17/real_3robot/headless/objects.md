코드 32cbe8cfb, 물체 세 개, 프로필이 바꾼 관제 키: clean_max_laps=2 dock_front=true clean_edge_every=1 dock_exit_replan=true clean_avoid=true clean_home_dock=true clean_route_legs=true clean_skip_parked=true clean_nav2_avoid=true clean_trim_parked=true clean_avoid_remember=true clean_avoid_near_shelf=true clean_avoid_edge=true clean_avoid_hold=true clean_avoid_sweep=true clean_hold_eta=true clean_private_leave=true clean_share=true clean_wait_near_m=0 eta_profile=rpp clean_edge_corner_radius_m=0.12 clean_edge_gap_m=0.045 clean_edge_end_in_m=0.075

| seed | 접촉 | 주문 출고 | 위반 | 청소 바퀴 | 격리 | 판정 |
|---|---|---|---|---|---|---|
| 241 | 0 | 4/4 | 0 | 1/2 | 0 | **미달** |
| 242 | 0 | 4/4 | 0 | 1/2 | 1 | **미달** |
| 243 | 0 | 4/4 | 0 | 0/2 | 1 | **미달** |

| seed | 주문 끝 s | 청소 끝 s | 덮은 비율 | 로봇 사이 최소 몸 틈 m | 물체와 최소 틈 m | 양보 | 막힘(STUCK) | 포기한 줄 | 가장자리 다리 끝냄/미룸/포기 | 물체 앞 멈춤 |
|---|---|---|---|---|---|---|---|---|---|---|
| 241 | 358.7 | - | 0.595 | 0.0261 | pode1 0.0645, pode2 0.0336, pode3 0.094 | 56 | 11 | 16 | 1/11/7 | 58 |
| 242 | 369.0 | - | 0.773 | 0.0424 | pode1 0.094, pode2 0.029, pode3 0.0642 | 63 | 5 | 11 | 0/12/8 | 67 |
| 243 | 375.2 | - |  | 0.0651 | pode1 0.0699, pode2 0.034, pode3 0.094 | 39 | 13 | 4 | 0/6/4 | 45 |

- seed 242 격리: (1461.1, 'pode2', 'ROBOT_ISOLATED', "STALLED; holds ['HALL']")
- seed 243 격리: (1666.5, 'pode2', 'ROBOT_ISOLATED', "STALLED; holds ['HALL']")
