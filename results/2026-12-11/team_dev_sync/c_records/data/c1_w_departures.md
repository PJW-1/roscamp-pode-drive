# W에서 떠나는 지시(세 판). 자리는 지시 직전 robots.csv(AMCL), keepout은 1 cm 마스크(arena_maps FINE_M)

WORK_DOCK keepout 열린 상자(dock_openings): x 1.720 ~ 1.947, y 0.435 ~ 0.593. W 노드 (1.887, 0.495), W_F (1.83, 0.465).

| 판 | t s | 로봇 | 지시 | 도킹 보고 | 자리 x, y | 1 cm 마스크에서 keepout | 열린 상자 아래 m | 15 s 안 planner 실패(그때 출발 자리) | 다음 사건 |
|---|---|---|---|---|---|---|---|---|---|
| 넷째 run1 | 38.4 | pode1 | base to O_X | x -5.9 cm, y -6.1 cm, yaw 0.0 deg | 1.8379, 0.4418 | 아니오 | -0.007 | 0 | 54.1 SEGMENT_DONE pode1-7 seq 1 (follow_path) to O_X |
| 넷째 run1 | 55.2 | pode2 | base to O_IN | x -6.4 cm, y -6.4 cm, yaw 0.0 deg | 1.8366, 0.4334 | 아니오 | 0.002 | 0 | 59.3 SEGMENT_DONE pode2-14 seq 1 (nav_goal) to M_E |
| 넷째 run1 | 76.3 | pode3 | base to O_X | x -6.2 cm, y -6.6 cm, yaw 0.0 deg | 1.8406, 0.4237 | 예 | 0.011 | 0 | 91.8 SEGMENT_DONE pode3-22 seq 1 (follow_path) to O_X |
| 넷째 run1 | 106.0 | pode1 | base to O_IN | x -6.6 cm, y -7.3 cm, yaw 0.0 deg | 1.8300, 0.4264 | 예 | 0.009 | 0 | 110.2 SEGMENT_DONE pode1-33 seq 1 (nav_goal) to M_E |
| 넷째 run1 | 130.9 | pode2 | base to O_X | x -6.3 cm, y -6.9 cm, yaw 0.0 deg | 1.8371, 0.4246 | 예 | 0.010 | 0 | 146.2 SEGMENT_DONE pode2-42 seq 1 (follow_path) to O_X |
| 넷째 run1 | 155.3 | pode3 | base to O_IN | x -6.7 cm, y -5.8 cm, yaw 0.0 deg | 1.8225, 0.4257 | 예 | 0.009 | 0 | 159.4 SEGMENT_DONE pode3-52 seq 1 (nav_goal) to M_E |
| 넷째 run1 | 179.9 | pode1 | base to O_X | x -6.0 cm, y -7.2 cm, yaw 0.0 deg | 1.8444, 0.4185 | 예 | 0.017 | 0 | 195.3 SEGMENT_DONE pode1-61 seq 1 (follow_path) to O_X |
| 넷째 run1 | 204.6 | pode2 | base to O_X | x -6.1 cm, y -6.4 cm, yaw 0.0 deg | 1.8402, 0.4294 | 예 | 0.006 | 0 | 219.9 SEGMENT_DONE pode2-72 seq 1 (follow_path) to O_X |
| 여섯째 run1 | 37.8 | pode1 | base to O_X | x -6.9 cm, y -6.1 cm, yaw 0.0 deg | 1.8380, 0.4177 | 예 | 0.017 | 0 | 53.6 SEGMENT_DONE pode1-7 seq 1 (follow_path) to O_X |
| 여섯째 run1 | 54.2 | pode2 | base to O_IN | x -6.9 cm, y -7.1 cm, yaw 0.0 deg | 1.8356, 0.4239 | 예 | 0.011 | 0 | 58.1 SEGMENT_DONE pode2-14 seq 1 (nav_goal) to M_E |
| 여섯째 run1 | 76.5 | pode3 | base to O_X | x -6.9 cm, y -6.1 cm, yaw 0.0 deg | 1.8313, 0.4324 | 아니오 | 0.003 | 0 | 91.8 SEGMENT_DONE pode3-22 seq 1 (follow_path) to O_X |
| 여섯째 run1 | 105.1 | pode1 | base to O_X | x -6.5 cm, y -7.0 cm, yaw 0.0 deg | 1.8362, 0.4148 | 예 | 0.020 | 0 | 120.2 SEGMENT_DONE pode1-33 seq 1 (follow_path) to O_X |
| 여섯째 run1 | 128.9 | pode2 | base to O_IN | x -6.6 cm, y -6.8 cm, yaw 0.0 deg | 1.8339, 0.4240 | 예 | 0.011 | 1 (1.83, 0.41) | 133.0 SEGMENT_DONE pode2-42 seq 1 (nav_goal) to M_E |
| 여섯째 run1 | 153.5 | pode3 | base to O_X | x -6.2 cm, y -7.6 cm, yaw 0.0 deg | 1.8295, 0.4221 | 예 | 0.013 | 0 | 168.6 SEGMENT_DONE pode3-51 seq 1 (follow_path) to O_X |
| 여섯째 run1 | 178.6 | pode1 | base to O_X | x -6.6 cm, y -6.8 cm, yaw 0.0 deg | 1.8351, 0.4230 | 예 | 0.012 | 0 | 194.1 SEGMENT_DONE pode1-61 seq 1 (follow_path) to O_X |
| 여섯째 run1 | 201.2 | pode2 | base to O_IN | x -6.1 cm, y -6.9 cm, yaw 0.0 deg | 1.8351, 0.4146 | 예 | 0.020 | 8 (1.84, 0.41) | 204.4 BLOCKED_WAIT stands before something on the way to O_IN |
| 여섯째 run2 | 38.2 | pode1 | base to O_X | x -6.4 cm, y -6.1 cm, yaw 0.0 deg | 1.8359, 0.4254 | 예 | 0.010 | 0 | 53.9 SEGMENT_DONE pode1-7 seq 1 (follow_path) to O_X |
| 여섯째 run2 | 55.1 | pode2 | base to O_IN | x -6.7 cm, y -6.2 cm, yaw 0.0 deg | 1.8354, 0.4208 | 예 | 0.014 | 0 | 59.2 SEGMENT_DONE pode2-14 seq 1 (nav_goal) to M_E |
| 여섯째 run2 | 78.0 | pode3 | base to O_X | x -6.8 cm, y -6.6 cm, yaw 0.0 deg | 1.8318, 0.4235 | 예 | 0.011 | 0 | 93.3 SEGMENT_DONE pode3-23 seq 1 (follow_path) to O_X |
| 여섯째 run2 | 105.6 | pode1 | base to O_IN | x -5.7 cm, y -6.8 cm, yaw 0.0 deg | 1.8369, 0.4265 | 예 | 0.008 | 0 | 110.6 SEGMENT_DONE pode1-33 seq 1 (nav_goal) to M_E |
| 여섯째 run2 | 129.8 | pode2 | base to O_X | x -6.3 cm, y -6.2 cm, yaw 0.0 deg | 1.8295, 0.4287 | 예 | 0.006 | 0 | 145.3 SEGMENT_DONE pode2-42 seq 1 (follow_path) to O_X |
| 여섯째 run2 | 153.5 | pode3 | base to O_IN | x -6.6 cm, y -7.0 cm, yaw 0.0 deg | 1.8309, 0.4171 | 예 | 0.018 | 0 | 157.9 SEGMENT_DONE pode3-52 seq 1 (nav_goal) to M_E |
| 여섯째 run2 | 177.8 | pode1 | base to O_X | x -6.1 cm, y -6.3 cm, yaw 0.0 deg | 1.8412, 0.4176 | 예 | 0.017 | 0 | 193.1 SEGMENT_DONE pode1-61 seq 1 (follow_path) to O_X |
| 여섯째 run2 | 201.5 | pode2 | base to O_X | x -6.2 cm, y -6.0 cm, yaw 0.0 deg | 1.8368, 0.4378 | 아니오 | -0.003 | 0 | 216.4 SEGMENT_DONE pode2-70 seq 1 (follow_path) to O_X |
