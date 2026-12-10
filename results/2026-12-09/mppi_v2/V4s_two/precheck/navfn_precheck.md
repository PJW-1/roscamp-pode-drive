# V4s_two 판 전 확인: 정적 카트 두 개일 때 NavFn 전역 계획 (2026-12-10)

Gazebo 없이 map_server + keepout 서버 + planner_server(global_costmap)만 띄워(도메인 87) 출발 (0.49, 0.625, 110°) → goal (1.645, 0.55, 0°) 계획을 하나씩 뽑았다. 다시 돌리기: `bash run.sh`.

## 쓴 설정(시뮬 Nav2와 같은 파일)

- 파라미터: `/home/ane/gg_build/mppi-v2/install/pode_nav_config/share/pode_nav_config/params/nav2_params.yaml`(저장소 `pode/pode_nav_config/params/nav2_params.yaml`과 같음) 위에 `keepout.yaml`을 덧붙인 것. 시뮬 launch(`launch_parts.sim_nav_params` → `nav2.launch.py`)는 global costmap · planner 값을 바꾸지 않는다. `nav_overrides/mppi_v2_V4s.yaml`은 controller_server만 바꾼다.
- global costmap: resolution 0.025, footprint 0.12 × 0.12 상자 + footprint_padding 0.01(inscribed 0.07 m), inflation_radius 0.15, cost_scaling_factor 15.0, track_unknown_space true, keepout 필터 켬. 라이다가 없어 obstacle_layer만 뺐다.
- NavFn: tolerance 0.05, use_astar false, allow_unknown true.
- 지도: `/home/ane/gg_build/mppi-v2/install/fleet_gz_sim/share/fleet_gz_sim/maps/arena_v7_a.yaml`(v7 기본 갈래 a, 0.025 m, 원점 -0.15, -0.15). keepout: 같은 폴더 `arena_v7_keepout.yaml`(0.01 m).
- 카트: 지도 사본(`gen/map_b.pgm`, `gen/map_c.pgm`)에 카트 사각형과 넓이가 겹치는 칸을 점유로 칠했다(카트마다 6 × 5 = 30칸). 겹치는 칸을 모두 칠하므로 칠한 카트는 실제보다 한 변마다 최대 한 칸(0.025 m) 크고, 남은 틈은 실제보다 좁게 들어간다: 카트1(실제 x 0.79~0.91, y 0.634~0.734)은 x 0.775~0.925, y 0.625~0.75로 칠해짐. 시뮬에서는 라이다가 카트 면만 찍으므로 실제 costmap 모양은 조금 다를 수 있다.

## 결과

통로 판정은 x 0.79~0.919 구간의 경로 점 y로 한다. 틈 비용은 틈 안(칸 중심 기준)의 x 열마다 최소 비용을 구하고, 그 가운데 가장 큰 값을 적었다(그 틈을 지날 때 넘어야 할 병목). 253 이상이면 NavFn이 지나가지 못한다.

| 갈래 | 계획 | 통로 (y 범위) | 길이 m | 카트1까지 최소 m | 카트2까지 최소 m | 카트1 남쪽 틈 | 카트1 북쪽 틈 | 카트2 남쪽 틈 | 카트2 북쪽 틈 |
|---|---|---|---|---|---|---|---|---|---|
| (a) 카트 없음 | 나옴 | 가운데 (0.575) | 1.202 | 0.059 | 0.231 | 0 | 254 막힘 | 0 | 254 막힘 |
| (b) 카트1 | 나옴 | 남쪽 (0.163) | 1.947 | 0.290 | 0.081 | 160 | 254 막힘 | 0 | 254 막힘 |
| (c) 카트1 + 카트2 | 나옴 | 가운데 (0.500~0.517) | 1.217 | 0.117 | 0.156 | 160 | 254 막힘 | 110 | 254 막힘 |

(a)에는 카트가 없으므로 카트까지 거리는 카트가 놓일 자리까지 잰 값이다. (b)의 카트2 거리도 같다. 틈 이름: 카트1 남쪽 = 카트1과 진열대 W 북쪽 면(0.404~0.634), 카트1 북쪽 = 카트1과 진열대 A(2 cm), 카트2 남쪽 = 카트2와 남쪽 벽(0~0.244), 카트2 북쪽 = 카트2와 진열대 W 남쪽 면(2 cm).

- (b)는 남쪽 통로로 간다. Gazebo V4s_hall에서도 30판 모두 계획이 한 번 이상 가운데 띠 밖(남쪽)으로 나갔다(`plan_in_band` 0/30). 다만 실제 궤적은 RPP 7/10 · A3 5/10 · A2_40 8/10이 가운데 통로로 갔다(계획이 두 길을 오감, 기준 11.3절 바로잡음). 이 도구는 첫 계획만 보므로(길 유지 노드 흉내 없음) 첫 계획이 남쪽이라는 점까지만 맞춰 본 검산이다.
- (c)는 두 틈이 모두 열려 있고, 계획은 가운데 통로의 카트1 남쪽 틈(y ≈ 0.50~0.52)으로 간다. 북쪽 급행 차선은 keepout으로 막혀 있다(254).
- 틈 가운데 열(x 0.8625)의 비용(남→북). 카트1 남쪽 틈: 254 253 253 233 160 160 233 253 253. (c)의 카트2 남쪽 틈: 253 253 233 160 110 160 233 253 253 254. 두 틈 모두 inscribed(253) 띠 사이에 253보다 낮은 칸이 4~5칸 남는다. 카트2 남쪽 틈의 병목(110)이 카트1 남쪽 틈(160)보다 낮지만, 남쪽으로 돌면 0.73 m 더 길어서 NavFn은 가운데를 고른다.
- 북쪽 2 cm 틈 두 곳은 어느 갈래에서나 254로 막힌다.

## 파일

`precheck.py`(지도 · 파라미터 만들기, 계획 · costmap 받기), `bench.launch.py`(lattice_prep 판을 베껴 고정 TF만 출발 자리로 바꿈), `run.sh`, `env.sh`, `plot.py`, `plan_{a,b,c}.json`, `plan_{a,b,c}_path.csv`, `navfn_precheck.png`, `gen/`(지도 사본, 파라미터, costmap 배열, launch 기록).
