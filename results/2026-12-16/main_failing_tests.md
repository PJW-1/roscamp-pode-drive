# main c31e228c에서도 실패하는 fleet_core 시험 12개 (2026-12-16)

이 브랜치와 상관없다. 세 시험 파일(`test_fleet_map.py` · `test_layout_v7.py` · `test_zone_release.py`)은 `5793d7275`에서 124개가 모두 통과했고, 바로 다음 지도 커밋 `c7393683a`(12-14, 출고 O 도킹을 서쪽 벽 정면 마커 ID 3으로)부터 12개가 실패한다. O가 (0.285, 0.887)에서 (0.213, 0.887)로 옮겨졌는데, 시험의 기댓값이나 준비 장면(경고 목록, 나가는 길, 구역까지 거리)이 옛 지도에 맞춰져 있다. 여기서는 고치지 않았다.

| 시험 | 실패 까닭 |
|---|---|
| `test_fleet_map.py::test_v7_warns_of_two_paths_beside_a_zone_they_do_not_list` | 경고가 둘(O_IN→O_F 옆 EXPRESS, W_X→O_X 옆 HALL)이어야 하는데 HALL 하나만 나온다 |
| `test_layout_v7.py::test_v7_docks_and_parking` | O 자리가 x 0.285여야 하는데 0.213이다 |
| `test_layout_v7.py::test_v7_routes` | O에서 나가는 길의 첫 점이 O보다 0.05 m 넘게 서쪽이어야 하는데(x < 0.163) 0.200이다 |
| `test_layout_v7.py::test_v7_north_wall_is_the_slam_measurement_and_the_express_stays_open` | O 자리가 x 0.285여야 하는데 0.213이다 |
| `test_layout_v7.py::test_v7_express_runs_straight_on_the_lane_from_the_arc_to_o` | O 자리가 x 0.285여야 하는데 0.213이다 |
| `test_zone_release.py::test_a_robot_leaving_its_node_is_measured_from_its_report_even_within_the_margin[order_off]` | 준비 단계: O_OUT에 못 미쳐 선 로봇이 OUT_DOCK에서 0.135 m 안이어야 하는데 0.1355 m다 |
| `test_zone_release.py::test_a_robot_leaving_its_node_is_measured_from_its_report_even_within_the_margin[order_on]` | 위와 같다 |
| `test_zone_release.py::test_a_robot_standing_within_the_margin_of_its_node_is_measured_from_the_node[order_off]` | 위와 같다 |
| `test_zone_release.py::test_a_robot_standing_within_the_margin_of_its_node_is_measured_from_the_node[order_on]` | 위와 같다 |
| `test_zone_release.py::test_a_robot_farther_than_the_margin_from_its_node_is_measured_from_its_report[order_off]` | 위와 같다 |
| `test_zone_release.py::test_a_robot_farther_than_the_margin_from_its_node_is_measured_from_its_report[order_on]` | 위와 같다 |
| `test_zone_release.py::test_a_record_made_with_zone_clear_m_measures_a_standing_robot_from_its_report` | 위와 같다 |

## 가끔 실패하는 시험 (12-16 main 병합 확인 때)

`pode/pode_plan_keep/test/test_plan_keep_node.py`의 시간 조건 시험 두 개(`test_timed_holds_a_short_block_then_changes`, `test_timed_does_not_go_back_through_a_spot_that_was_blocked`)가 PC 부하 평균 14 ~ 18에서 되풀이 19번 가운데 6번쯤 실패했다. 실패한 판의 로그는 `compute_path_to_pose is not up`이다: 가짜 길 계산 서버를 `PLANNER_WAIT_S` 1.0 s 안에 못 찾아 빈 길로 답했고, 시간 조건 계산까지 가지 않았다. 그 코드는 이번 병합에서 바뀌지 않았다. 옛 main 코드와 새 코드를 번갈아 3번씩 돌렸을 때는 둘 다 실패 0이었다. 왜 서버를 놓치는지는 확인하지 않았다. 실물 12-16 로그에는 주행 중 이 줄이 없다.
